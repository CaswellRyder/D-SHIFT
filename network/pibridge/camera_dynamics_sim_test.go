//go:build paired_sim

package pibridge

import (
	"bytes"
	"encoding/binary"
	"encoding/hex"
	"encoding/json"
	"flag"
	"io"
	"math"
	"net/http"
	"net/url"
	"sync"
	"testing"
	"time"

	"dtr.local/link/laptop"
	"dtr.local/link/protocol"
)

var cameraPlantURL = flag.String("camera-plant-url", "", "base loopback HTTP URL for the camera dynamics plant")
var cameraTarget = flag.String("camera-target", "", "expected selected target label in the camera dynamics plant")
var cameraESC1D = flag.Bool("camera-esc-1d", false, "run camera tests against the four-fan 1D ESC dry-run sketch")

func cameraManualExecutable(t *testing.T) string {
	t.Helper()
	if *cameraESC1D && *pairedFourFanSketch == "" {
		return buildPairedFourFan1D(t)
	}
	return pairedFourFanExecutable(t)
}

// The two triangle fixtures share a centered outer box. Their opening
// centroids sit on opposite sides of camera height. The box center is about
// +5 cm, and one sixth of its 1.397 m height is about 23 cm. Allow for pixels.
var cameraTriangleApex = flag.String("camera-triangle-apex", "", "triangle fixture apex: up or down")

const cameraStepSeconds = 0.1

type cameraPlantPose struct {
	TimeS     float64    `json:"time_s"`
	PositionM [3]float64 `json:"position_m"`
	Heading   float64    `json:"heading_deg"`
}

type cameraPlantFrame struct {
	ESCProfile string           `json:"esc_profile"`
	ID         uint64           `json:"frame_id"`
	SHA256     string           `json:"frame_sha256"`
	Plant      *cameraPlantPose `json:"plant"`
	Truth      *struct {
		Label   string  `json:"label"`
		YawDeg  float64 `json:"yaw_deg"`
		ElevM   float64 `json:"elev_m"`
		TravelM float64 `json:"travel_m"`
	} `json:"truth"`
}

// Compare image-derived steering against fixture geometry carried only by /step.
// Hold the two angle/height bounds fixed across lenses, mounts and ESC profiles.
func (frame cameraPlantFrame) checkFixtureMapping(t *testing.T, target *protocol.Target) {
	t.Helper()
	want := frame.Truth
	if want == nil || target == nil || target.Label != want.Label ||
		target.YawDeg == nil || target.ElevM == nil || target.TravelM == nil {
		t.Fatalf("frame %d missing matched fixture and metric target: truth=%+v target=%+v", frame.ID, want, target)
	}
	if math.Abs(math.Remainder(*target.YawDeg-want.YawDeg, 360)) > 3 ||
		math.Abs(*target.ElevM-want.ElevM) > 0.05 ||
		math.Abs(*target.TravelM-want.TravelM) > 0.12*want.TravelM {
		t.Fatalf("frame %d %s mapping: estimated yaw/elevation/travel %.2f deg %.3f m %.3f m, world fixture %.2f deg %.3f m %.3f m",
			frame.ID, want.Label, *target.YawDeg, *target.ElevM, *target.TravelM, want.YawDeg, want.ElevM, want.TravelM)
	}
}

// Camera frame IDs live in Vision telemetry. The firmware instead returns the
// transport sequence of the E2 it read; capture that actual E2 and E3 pair.
type cameraBusTrace struct {
	mu   sync.Mutex
	e1   uint16
	last uint16
	e2   map[uint16]cameraE2Write
	e3   map[uint16]E3
}

type cameraE2Write struct {
	frame     [FrameSize]byte
	e1Seq     uint16
	completed time.Time
}

func (c *cameraBusTrace) record(writing bool, frame []byte) {
	c.mu.Lock()
	defer c.mu.Unlock()
	if writing && frame[0] == MagicE1 {
		c.e1 = binary.LittleEndian.Uint16(frame[6:8])
	} else if writing && frame[0] == MagicE2 {
		c.last = binary.LittleEndian.Uint16(frame[6:8])
		c.e2[c.last] = cameraE2Write{frame: [FrameSize]byte(frame), e1Seq: c.e1, completed: time.Now()}
	} else if !writing {
		if reply, err := DecodeE3(frame); err == nil && reply.AckMagic == MagicE2 {
			c.e3[reply.AckSeq] = reply
		}
	}
}

func (c *cameraBusTrace) lastWrite() uint16 {
	c.mu.Lock()
	defer c.mu.Unlock()
	return c.last
}

func (c *cameraBusTrace) lastControl() uint16 {
	c.mu.Lock()
	defer c.mu.Unlock()
	return c.e1
}

func (c *cameraBusTrace) sentAfterControl(seq, control uint16) bool {
	c.mu.Lock()
	defer c.mu.Unlock()
	return c.e2[seq].e1Seq > control
}

func (c *cameraBusTrace) assertShadow(t *testing.T, g GuidanceSnapshot, seq uint16, epoch uint64) {
	t.Helper()
	c.mu.Lock()
	write, hasE2 := c.e2[seq]
	ack, hasE3 := c.e3[seq]
	c.mu.Unlock()
	wire := write.frame
	if !hasE2 || !hasE3 || ack.AckMagic != MagicE2 || ack.AckSeq != seq ||
		ack.LastE2Seq != seq || ack.AckResult != AckShadowLogged ||
		ack.Mode != ESPManual || ack.Flags&E3VisionFresh == 0 {
		t.Fatalf("frame %d missing matched wire E2/E3 shadow pair: seq=%d wire=% x E3=%+v",
			g.Seq, seq, wire, ack)
	}

	// Age is measured again by the worker at send time. Check the captured
	// frame's identity and data around the age bytes.
	expected, ok := g.motorFrame(g.FetchedAt, ack.Session, seq, uint32(epoch))
	want, err := EncodeE2(expected)
	if !ok || err != nil || !bytes.Equal(wire[:20], want[:20]) || wire[23] != crc8b(wire[:23]) {
		t.Fatalf("frame %d sent different camera E2 data: got=% x want=% x err=%v", g.Seq, wire, want, err)
	}
	elapsed := float64(write.completed.Sub(g.FetchedAt)) / float64(time.Millisecond)
	age := binary.LittleEndian.Uint16(wire[20:22])
	if age < expected.AgeMS || float64(age) > float64(expected.AgeMS)+math.Ceil(elapsed) ||
		(g.AgeMS != nil && age == UnknownAge) || wire[22] < expected.Lost100MS ||
		float64(wire[22]) > float64(expected.Lost100MS)+math.Ceil(elapsed/100) ||
		(g.LostMS != nil && wire[22] == UnknownLost) {
		t.Fatalf("frame %d invalid E2 target/loss age: %d/%d elapsed %.1f ms", g.Seq, age, wire[22], elapsed)
	}
}

func (c *cameraBusTrace) assertTriangleOpening(t *testing.T, seq uint16, target *protocol.Target, apex string) {
	t.Helper()
	c.mu.Lock()
	write, ok := c.e2[seq]
	c.mu.Unlock()
	cm := int16(binary.LittleEndian.Uint16(write.frame[16:18]))
	if !ok || write.frame[12]&E2ElevValid == 0 || target == nil || target.ElevM == nil ||
		cm != int16(math.Round(*target.ElevM*100)) ||
		!((apex == "down" && cm >= 20 && cm <= 35) || (apex == "up" && cm >= -26 && cm <= -12)) {
		t.Fatalf("triangle apex=%s: expected matching signed neutral-frame opening elevation in operator and E2, got target=%+v wire_cm=%d", apex, target, cm)
	}
	t.Logf("neutral triangle apex=%s operator and acknowledged E2 opening elevation=%+d cm", apex, cm)
}

type coupledCameraSim struct {
	*pairedSim
	client   *laptop.Client
	source   *Source
	trace    *cameraBusTrace
	http     *http.Client
	stepURL  string
	last     cameraPlantFrame
	rejected int
}

func (c *coupledCameraSim) advance(t *testing.T, phase string, outputs, want [4]int16) cameraPlantFrame {
	t.Helper()
	if outputs != want {
		t.Fatalf("%s sketch outputs before plant step: got %v want %v", phase, outputs, want)
	}
	payload, err := json.Marshal(struct {
		Outputs [4]int16 `json:"outputs"`
		DT      float64  `json:"dt"`
	}{Outputs: outputs, DT: cameraStepSeconds})
	if err != nil {
		t.Fatal(err)
	}
	req, err := http.NewRequestWithContext(c.ctx, http.MethodPost, c.stepURL, bytes.NewReader(payload))
	if err != nil {
		t.Fatal(err)
	}
	req.Header.Set("Content-Type", "application/json")
	resp, err := c.http.Do(req)
	if err != nil {
		t.Fatalf("%s camera plant step: %v", phase, err)
	}
	defer resp.Body.Close()
	if resp.StatusCode != http.StatusOK {
		body, _ := io.ReadAll(io.LimitReader(resp.Body, 1024))
		t.Fatalf("%s camera plant step: %s %s", phase, resp.Status, body)
	}
	var row cameraPlantFrame
	if err := json.NewDecoder(io.LimitReader(resp.Body, 2*1024*1024)).Decode(&row); err != nil {
		t.Fatalf("%s camera plant response: %v", phase, err)
	}
	wantProfile := "3d"
	if *cameraESC1D {
		wantProfile = "1d"
	}
	if row.ESCProfile != wantProfile {
		t.Fatalf("camera plant ESC profile=%q, expected %s", row.ESCProfile, wantProfile)
	}
	if row.ID <= c.last.ID || row.Plant == nil {
		t.Fatalf("%s did not advance camera frame: previous=%d latest=%+v", phase, c.last.ID, row)
	}
	if digest, err := hex.DecodeString(row.SHA256); err != nil || len(digest) != 32 {
		t.Fatalf("%s frame %d has invalid rendered frame SHA-256 %q", phase, row.ID, row.SHA256)
	}
	if c.last.Plant != nil && math.Abs(row.Plant.TimeS-c.last.Plant.TimeS-cameraStepSeconds) > 1e-8 {
		t.Fatalf("%s modeled time: prev=%g current=%g, want dt=%g",
			phase, c.last.Plant.TimeS, row.Plant.TimeS, cameraStepSeconds)
	}
	c.last = row
	return row
}

func (c *coupledCameraSim) observe(t *testing.T, phase string, allowShadow bool) protocol.Telemetry {
	t.Helper()
	// A step publishes one observation. Leave it in place until the actual
	// Source, worker, sketch and operator transport have processed it.
	beforeFetch := c.trace.lastWrite()
	for attempt := range 3 {
		c.source.Fetch(c.ctx)
		v := c.source.Snapshot(time.Now())
		if v.Source != "unavailable" || v.Error != "source_error" {
			break
		}
		t.Logf("%s frame=%d source fetch %d unavailable", phase, c.last.ID, attempt+1)
	}
	g := c.source.Guidance(time.Now())
	if !allowShadow && (!g.Ready || g.Seq != c.last.ID) {
		t.Fatalf("%s must suppress a fresh camera sample: frame=%d guidance=%+v", phase, c.last.ID, g)
	}
	// Use an E1 cycle that started after Fetch. An older cycle can have
	// already captured the previous guidance row, with no frame ID in E2.
	afterFetch := c.trace.lastControl()
	matchFrame := func(telem protocol.Telemetry) bool {
		return telem.Vision.Source == "camera" && telem.Vision.Ready &&
			telem.Vision.FrameSequence != nil && *telem.Vision.FrameSequence == c.last.ID &&
			telem.Vision.Intent != nil && telem.ESPStatus != nil
	}
	if allowShadow && g.Ready {
		telem := c.awaitGround(t, c.client, phase+" camera frame and matching shadow acknowledgment", func(telem protocol.Telemetry) bool {
			esp := telem.ESPStatus
			if !matchFrame(telem) || !pairedManual(telem) || telem.AutoActive || *telem.Vision.Intent != g.Cmd {
				return false
			}
			shadowed := esp.VisionFresh && esp.AckMagic == "E2" &&
				esp.AckResult == "SHADOW_LOGGED" && esp.AckSeq == esp.LastE2Seq &&
				c.trace.sentAfterControl(esp.LastE2Seq, afterFetch) && esp.E2AgeMS != nil
			return shadowed || (!g.fresh(time.Now()) && esp.AckMagic == "E1")
		})
		if g.Seq != c.last.ID {
			t.Fatalf("%s Source guidance seq=%d, camera seq=%d", phase, g.Seq, c.last.ID)
		}
		if seq := telem.ESPStatus.LastE2Seq; c.trace.sentAfterControl(seq, afterFetch) {
			c.trace.assertShadow(t, g, seq, telem.ControlEpoch)
			// Guidance can still describe the prior tracking sample when
			// current frame coordinates have already dropped the target.
			if followsTarget(g.Cmd) && telem.Vision.Target != nil && telem.Vision.Target.Label != g.Label {
				t.Fatalf("%s operator target differs from shadow guidance for frame %d: operator=%s guidance=%s",
					phase, c.last.ID, telem.Vision.Target.Label, g.Label)
			}
			if telem.ESPStatus.AckMagic != "E2" {
				t.Logf("%s frame=%d matched wire shadow E2/E3=%d before guidance expired, operator latest acknowledgment is E1",
					phase, c.last.ID, seq)
			}
			return telem
		}
	}

	// A rejected guidance row may remain a valid display observation. Its
	// predecessor's E2 can still be marked fresh, so look for new E2 traffic
	// rather than interpreting VisionFresh as acceptance of this camera row.
	var firstE1, firstE2 uint16
	telem := c.awaitGround(t, c.client, phase+" camera frame without a new E2", func(telem protocol.Telemetry) bool {
		if !matchFrame(telem) || telem.ESPStatus.AckMagic != "E1" {
			return false
		}
		if firstE1 == 0 {
			firstE1, firstE2 = telem.ESPStatus.LastE1Seq, telem.ESPStatus.LastE2Seq
			return false
		}
		return telem.ESPStatus.LastE1Seq != firstE1
	})
	// E-stop was reflected before this observation began, so no E2 may
	// cross the entire fetch. In MANUAL, a previous row can still be in
	// flight when the source changes. Drain it before checking for silence.
	baseline := beforeFetch
	if allowShadow {
		baseline = firstE2
	}
	if after := c.trace.lastWrite(); after != baseline || telem.ESPStatus.LastE2Seq != baseline {
		t.Fatalf("%s frame %d generated E2 while shadow was unavailable: %d -> %d (operator=%d)",
			phase, c.last.ID, baseline, after, telem.ESPStatus.LastE2Seq)
	}
	if allowShadow {
		c.rejected++
		t.Logf("%s frame=%d intent=%s stayed visible without a verified new shadow E2, last E2=%d",
			phase, c.last.ID, *telem.Vision.Intent, telem.ESPStatus.LastE2Seq)
	}
	return telem
}

func followsTarget(intent string) bool {
	return intent == "TRACK" || intent == "ENTER"
}

func TestPairedPiXIAOCameraDynamics(t *testing.T) {
	if *cameraPlantURL == "" {
		t.Skip("requires -camera-plant-url pointing to the running camera plant")
	}
	base, err := url.Parse(*cameraPlantURL)
	if err != nil {
		t.Fatal(err)
	}
	if (base.Path != "" && base.Path != "/") || base.RawQuery != "" {
		t.Fatal("-camera-plant-url must be a base URL")
	}
	source, err := NewSource(base.JoinPath("api", "telemetry").String())
	if err != nil {
		t.Fatal(err)
	}
	trace := &cameraBusTrace{e2: make(map[uint16]cameraE2Write), e3: make(map[uint16]E3)}
	s := startPairedSimWithTrace(t, cameraManualExecutable(t), source, 90*time.Second, trace.record)
	s.assertFourFanProfile(t, *cameraESC1D)
	c := &coupledCameraSim{
		pairedSim: s, client: s.connectPaused(t), source: source, trace: trace,
		http:    &http.Client{Timeout: 6 * time.Second, CheckRedirect: source.client.CheckRedirect},
		stepURL: base.JoinPath("step").String(),
	}
	s.safety(t, c.client, "resume")
	s.awaitGround(t, c.client, "manual before first camera frame", func(telem protocol.Telemetry) bool {
		return pairedManual(telem) && !telem.AutoActive && telem.Vision.Source == "unavailable" &&
			!telem.Vision.Ready && telem.ESPStatus.LastE2Seq == 0
	})

	var zero [4]int16
	var tracked uint64
	var originalTarget *protocol.Target
	var neutral cameraPlantFrame
	for range 12 {
		neutral = c.advance(t, "neutral", s.signedOutputs(t), zero)
		telem := c.observe(t, "neutral", true)
		target := telem.Vision.Target
		if target != nil && target.YawDeg != nil && followsTarget(*telem.Vision.Intent) &&
			(*cameraTarget == "" || target.Label == *cameraTarget) && telem.ESPStatus.AckMagic == "E2" {
			tracked = neutral.ID
			originalTarget = target
			neutral.checkFixtureMapping(t, target)
			if *cameraTriangleApex != "" {
				trace.assertTriangleOpening(t, telem.ESPStatus.AckSeq, target, *cameraTriangleApex)
			}
			t.Logf("neutral frame=%d real detection=%s intent=%s E2/E3=%d %s",
				tracked, target.Label, *telem.Vision.Intent, telem.ESPStatus.AckSeq, telem.ESPStatus.AckResult)
			break
		}
	}
	if tracked == 0 {
		t.Fatalf("the camera model did not select a visible target accepted by production guidance (expected label %q)", *cameraTarget)
	}

	s.setEnable(t, true)
	s.awaitGround(t, c.client, "enabled before neutral arm hold", func(telem protocol.Telemetry) bool {
		return pairedManual(telem) && telem.ESPStatus.PhysicalEnable && !telem.ESPStatus.Armed
	})
	s.armNeutral(t, c.client)
	move := protocol.ManualPayload{Hold: true, Forward: .45, Yaw: .6}
	wantMove := [4]int16{0, 624, 484, 0}
	holdMove := func() [4]int16 {
		var outputs [4]int16
		s.manual(t, c.client, move)
		refresh := time.Now().Add(75 * time.Millisecond)
		s.awaitGround(t, c.client, "armed manual motion in the dry-run HAL", func(telem protocol.Telemetry) bool {
			if pairedManual(telem) && !telem.AutoActive && telem.Manual.Hold &&
				telem.ESPStatus.Armed && telem.ESPStatus.ManualFresh {
				outputs = s.signedOutputs(t)
				if outputs == wantMove {
					return true
				}
			}
			if now := time.Now(); !now.Before(refresh) {
				s.manual(t, c.client, move)
				refresh = now.Add(75 * time.Millisecond)
			}
			return false
		})
		return outputs
	}

	var loss uint64
	var changedBearing float64
	var moving cameraPlantFrame
	for i := range 60 {
		moving = c.advance(t, "manual motion", holdMove(), wantMove)
		telem := c.observe(t, "manual motion", true)
		if !pairedManual(telem) || telem.AutoActive || !telem.ESPStatus.Armed {
			t.Fatalf("camera frame %d changed manual control: %+v ESP=%+v", moving.ID, telem, telem.ESPStatus)
		}
		intent := *telem.Vision.Intent
		target := telem.Vision.Target
		if followsTarget(intent) && target != nil && target.Label == originalTarget.Label &&
			target.YawDeg != nil && telem.ESPStatus.AckMagic == "E2" {
			changedBearing = math.Max(changedBearing, *originalTarget.YawDeg-*target.YawDeg)
		}
		if loss == 0 && (intent == "LOST" || intent == "SEARCH") && telem.Vision.Target == nil &&
			telem.Vision.Avoid == nil && telem.ESPStatus.AckMagic == "E2" {
			loss = moving.ID
			t.Logf("manual frame=%d camera=%s E2/E3=%d %s",
				loss, intent, telem.ESPStatus.AckSeq, telem.ESPStatus.AckResult)
		}
		if i >= 9 && loss > tracked && changedBearing >= 3 {
			break
		}
	}
	yawDelta := math.Remainder(moving.Plant.Heading-neutral.Plant.Heading, 360)
	distance := math.Hypot(moving.Plant.PositionM[0]-neutral.Plant.PositionM[0],
		moving.Plant.PositionM[1]-neutral.Plant.PositionM[1])
	if loss <= tracked || yawDelta < 3 || moving.Plant.PositionM[0]-neutral.Plant.PositionM[0] < .02 || neutral.SHA256 == moving.SHA256 || changedBearing < 3 {
		t.Fatalf("manual outputs %v did not produce the expected camera changes: yaw_delta=%g distance_m=%g target=%d bearing_delta=%g loss=%d",
			wantMove, yawDelta, distance, tracked, changedBearing, loss)
	}
	t.Logf("manual outputs=%v moved %.3f m and turned %.2f deg in %.1f fixed simulated seconds across frames %d–%d, target bearing changed %.1f deg",
		wantMove, distance, yawDelta, moving.Plant.TimeS-neutral.Plant.TimeS, tracked, moving.ID, changedBearing)

	s.manual(t, c.client, protocol.ManualPayload{})
	s.awaitGround(t, c.client, "released manual input and zero dry-run outputs", func(telem protocol.Telemetry) bool {
		return pairedManual(telem) && !telem.Manual.Hold && !telem.ESPStatus.ManualFresh && s.signedOutputs(t) == zero
	})
	released := c.advance(t, "release", s.signedOutputs(t), zero)
	c.observe(t, "release", true)

	c.advance(t, "manual before E-stop", holdMove(), wantMove)
	holdMove()
	s.safety(t, c.client, "estop")
	s.awaitGround(t, c.client, "E-stop latch reflected with zero dry-run outputs", func(telem protocol.Telemetry) bool {
		esp := telem.ESPStatus
		return telem.BenchEstop && telem.BenchPaused && !telem.Manual.Hold && !telem.AutoActive &&
			esp != nil && esp.Mode == "estop" && esp.EstopLatched && !esp.Armed && s.signedOutputs(t) == zero
	})
	stopped := c.advance(t, "E-stop", s.signedOutputs(t), zero)
	c.observe(t, "E-stop", false)
	if c.rejected != 0 {
		t.Fatalf("%d expected manual shadow acknowledgments were missing", c.rejected)
	}
	t.Logf("release frame=%d and latched E-stop frame=%d both used outputs=%v, %d camera frame(s) did not yield guidance",
		released.ID, stopped.ID, zero, c.rejected)
}
