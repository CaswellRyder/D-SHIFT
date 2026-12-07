//go:build paired_sim

package pibridge

import (
	"bytes"
	"encoding/binary"
	"flag"
	"math"
	"net/http"
	"net/url"
	"path/filepath"
	"testing"
	"time"

	"dtr.local/link/protocol"
)

var cameraTriangleAuto = flag.Bool("camera-triangle-auto", false, "run closed-loop triangle guidance against a fresh software camera plant")

var pairedAutoPlant = flag.String("paired-auto-plant", "", "path to the host-only four-fan plant peer")

func autoPlantExecutable(t *testing.T) string {
	t.Helper()
	if *pairedAutoPlant == "" {
		if *cameraESC1D {
			return buildPairedFourFan1D(t, "-DDTR_TEST_AUTO_PLANT=1")
		}
		return buildPairedSketch(t, "-DDTR_AIRFRAME_4FAN=1", "-DDTR_ESC_3D_MODE=1", "-DDTR_TEST_AUTO_PLANT=1")
	}
	path, err := filepath.Abs(*pairedAutoPlant)
	if err != nil {
		t.Fatal(err)
	}
	return path
}

func TestPairedTriangleAutoFeedback(t *testing.T) {
	if !*cameraTriangleAuto {
		t.Skip("requires -camera-triangle-auto with a fresh software plant")
	}
	apex := *cameraTriangleApex
	direction := 1.
	switch apex {
	case "up":
		direction = -1
	case "down":
	default:
		t.Fatal("-camera-triangle-apex must be up or down")
	}
	base, err := url.Parse(*cameraPlantURL)
	if err != nil || base.Host == "" || (base.Path != "" && base.Path != "/") || base.RawQuery != "" {
		t.Fatal("-camera-plant-url must be a loopback base URL")
	}
	source, err := NewSource(base.JoinPath("api", "telemetry").String())
	if err != nil {
		t.Fatal(err)
	}
	trace := &cameraBusTrace{e2: make(map[uint16]cameraE2Write), e3: make(map[uint16]E3)}
	s := startPairedSimWithTrace(t, autoPlantExecutable(t), source, 90*time.Second, trace.record)
	s.assertFourFanProfile(t, *cameraESC1D)
	c := &coupledCameraSim{
		pairedSim: s, client: s.connectPaused(t), source: source, trace: trace,
		http:    &http.Client{Timeout: 6 * time.Second, CheckRedirect: source.client.CheckRedirect},
		stepURL: base.JoinPath("step").String(),
	}
	s.safety(t, c.client, "resume")
	s.awaitGround(t, c.client, "manual before first camera frame", func(telem protocol.Telemetry) bool {
		return pairedManual(telem) && !telem.AutoActive && telem.ESPStatus.LastE2Seq == 0
	})

	var zero [4]int16
	var neutral cameraPlantFrame
	for step := range 12 {
		neutral = c.advance(t, "neutral triangle acquisition", s.signedOutputs(t), zero)
		if step == 0 && math.Abs(neutral.Plant.TimeS-cameraStepSeconds) > 1e-8 {
			t.Fatalf("expected a fresh camera plant, found simulated time %.3f s", neutral.Plant.TimeS)
		}
		telem := c.observe(t, "neutral triangle acquisition", true)
		target := telem.Vision.Target
		if target != nil && target.Label == "yellow_triangle" && followsTarget(*telem.Vision.Intent) &&
			telem.ESPStatus.AckMagic == "E2" {
			trace.assertTriangleOpening(t, telem.ESPStatus.AckSeq, target, apex)
			break
		}
		if step == 11 {
			t.Fatal("neutral camera never acquired the yellow triangle")
		}
	}
	s.setEnable(t, true)
	s.awaitGround(t, c.client, "enabled before neutral arm", func(telem protocol.Telemetry) bool {
		return pairedManual(telem) && telem.ESPStatus.PhysicalEnable && !telem.ESPStatus.Armed
	})
	s.armNeutral(t, c.client)
	s.manual(t, c.client, protocol.ManualPayload{})
	s.awaitGround(t, c.client, "neutral arm input released", func(telem protocol.Telemetry) bool {
		return pairedManual(telem) && !telem.Manual.Hold && telem.ESPStatus.Armed &&
			!telem.ESPStatus.ManualFresh && s.signedOutputs(t) == zero
	})

	neutral = c.advance(t, "fresh frame before AUTO", s.signedOutputs(t), zero)
	source.Fetch(s.ctx)
	afterFetch := trace.lastControl()
	auto := s.mode(t, c.client, "auto")

	var openingBefore, openingAfter int16
	var movement float64
	var trackSteps int
	var liftStarted bool
	descentClamped := *cameraESC1D && apex == "up"
	maxSteps := 40
	if descentClamped {
		maxSteps = 8
	}
	for step := range maxSteps {
		if step != 0 {
			source.Fetch(s.ctx)
			afterFetch = trace.lastControl()
		}
		guidance := source.Guidance(time.Now())
		if !guidance.Ready || guidance.Seq != c.last.ID || guidance.Label != "yellow_triangle" ||
			!followsTarget(guidance.Cmd) {
			t.Fatalf("frame %d missing fresh yellow triangle TRACK/ENTER guidance: %+v", c.last.ID, guidance)
		}
		telem := s.awaitGround(t, c.client, "fresh triangle E2 applied in AUTO", func(telem protocol.Telemetry) bool {
			vision, esp := telem.Vision, telem.ESPStatus
			return telem.AutoActive && telem.Mode == "auto" && telem.ControlEpoch == auto.Epoch &&
				esp != nil && esp.Mode == "auto" && esp.Owner == "vision" && esp.Armed && esp.VisionFresh &&
				esp.AckMagic == "E2" && esp.AckResult == "APPLIED" && esp.AckSeq == esp.LastE2Seq &&
				trace.sentAfterControl(esp.AckSeq, afterFetch) &&
				vision.Ready && vision.Source == "camera" && vision.FrameSequence != nil &&
				*vision.FrameSequence == c.last.ID && vision.Intent != nil && *vision.Intent == guidance.Cmd
		})
		seq := telem.ESPStatus.AckSeq
		target := telem.Vision.Target
		trace.mu.Lock()
		write, hasWrite := trace.e2[seq]
		ack, hasAck := trace.e3[seq]
		trace.mu.Unlock()
		openingAfter = int16(binary.LittleEndian.Uint16(write.frame[16:18]))
		expected, ready := guidance.motorFrame(guidance.FetchedAt, ack.Session, seq, uint32(auto.Epoch))
		wire, encodeErr := EncodeE2(expected)
		if !hasWrite || !hasAck || ack.AckSeq != seq || ack.LastE2Seq != seq || ack.AckMagic != MagicE2 ||
			ack.Mode != ESPAuto || ack.AckResult != AckApplied || ack.Flags&E3VisionFresh == 0 ||
			!ready || encodeErr != nil || !bytes.Equal(write.frame[:20], wire[:20]) ||
			write.frame[12]&E2ElevValid == 0 ||
			target == nil || target.Label != "yellow_triangle" || target.ElevM == nil ||
			openingAfter != int16(math.Round(*target.ElevM*100)) {
			t.Fatalf("frame %d mismatched AUTO wire E2/E3 or target elevation: seq=%d wire_cm=%d ack=%+v target=%+v",
				c.last.ID, seq, openingAfter, ack, target)
		}
		if step == 0 {
			openingBefore = openingAfter
		}
		c.last.checkFixtureMapping(t, target)
		outputs := s.signedOutputs(t)
		if step == 0 && direction*float64(openingBefore) <= 0 {
			t.Fatalf("triangle apex=%s: unexpected initial AUTO elevation %+d cm", apex, openingBefore)
		}
		if descentClamped && (openingAfter >= 0 || outputs[0] != 0) {
			t.Fatalf("1D descent frame %d: expected a negative E2 elevation and zero lift, got elevation=%+d cm outputs=%v",
				c.last.ID, openingAfter, outputs)
		}
		// The E2 acknowledgment may precede the next actuator tick. Feed real
		// zero samples into the plant until the first nonzero lift is observed.
		if !liftStarted && outputs[0] != 0 {
			if direction*float64(outputs[0]) <= 0 {
				t.Fatalf("triangle apex=%s: fresh AUTO E2=%+d cm produced dry-run outputs=%v", apex, openingBefore, outputs)
			}
			liftStarted = true
		}
		if !descentClamped && step > 0 && movement >= .02 && math.Abs(float64(openingAfter)) < math.Abs(float64(openingBefore)) {
			break
		}
		row := c.advance(t, "AUTO triangle feedback", outputs, outputs)
		trackSteps++
		movement = direction * (row.Plant.PositionM[2] - neutral.Plant.PositionM[2])
	}
	if descentClamped {
		t.Logf("1D triangle apex=%s: %d fresh AUTO steps requested descent with zero lift, E2 elevation %+d -> %+d cm",
			apex, trackSteps, openingBefore, openingAfter)
	} else {
		if !liftStarted || movement < .02 || math.Abs(float64(openingAfter)) >= math.Abs(float64(openingBefore)) {
			t.Fatalf("triangle apex=%s after %d dry-run steps: signed vertical movement=%.3f m, opening error %+d -> %+d cm",
				apex, trackSteps, movement, openingBefore, openingAfter)
		}
		t.Logf("triangle apex=%s: %d AUTO steps moved %.3f m toward opening, E2 elevation %+d -> %+d cm",
			apex, trackSteps, movement, openingBefore, openingAfter)
	}

	s.safety(t, c.client, "estop")
	s.awaitGround(t, c.client, "latched E-stop and zero dry-run outputs", func(telem protocol.Telemetry) bool {
		esp := telem.ESPStatus
		return !telem.AutoActive && esp != nil && esp.Mode == "estop" && esp.EstopLatched &&
			!esp.Armed && s.signedOutputs(t) == zero
	})
	c.advance(t, "latched E-stop", s.signedOutputs(t), zero)
	c.observe(t, "latched E-stop", false)
}
