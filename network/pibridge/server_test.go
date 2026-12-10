package pibridge

import (
	"context"
	"dtr.local/link/protocol"
	"encoding/json"
	"math"
	"net"
	"net/http"
	"net/http/httptest"
	"net/netip"
	"os"
	"path/filepath"
	"strings"
	"testing"
	"time"
)

type recording struct {
	ok     bool
	busy   bool
	events []Event
}

func (r *recording) Healthy() bool { return r.ok }
func (r *recording) Mission(e Event) bool {
	if r.busy {
		return false
	}
	r.events = append(r.events, e)
	return r.ok
}
func (r *recording) Manual(e Event) bool { r.events = append(r.events, e); return r.ok }
func packet(k protocol.Kind, id protocol.SessionID, seq, tick uint64, v any) protocol.Packet {
	raw, _ := protocol.JSON(v)
	return protocol.Packet{Kind: k, Session: id, Sequence: seq, TickMS: tick, Payload: raw}
}

var addr = netip.MustParseAddrPort("127.0.0.1:12000")

func activate(t *testing.T, s *Server, now uint64) protocol.SessionID {
	t.Helper()
	w := s.Handle(packet(protocol.Hello, protocol.SessionID{}, 0, 0, protocol.HelloPayload{Nonce: strings.Repeat("ab", 16)}), addr, now)
	if w == nil {
		t.Fatal("welcome")
	}
	if s.Handle(packet(protocol.Poll, w.Session, 1, now, protocol.PollPayload{}), addr, now) == nil {
		t.Fatal("activate")
	}
	return w.Session
}
func TestFSMFreshnessExpiryAndBusy(t *testing.T) {
	r := &recording{ok: true}
	s := NewUnpausedBenchServer(r, nil)
	id := activate(t, s, 10)
	m := packet(protocol.Manual, id, 1, 10, protocol.ManualPayload{Hold: true, Forward: .5})
	if s.Handle(m, addr, 11) == nil {
		t.Fatal("manual")
	}
	if s.Handle(packet(protocol.Poll, id, 2, 11, protocol.PollPayload{}), netip.MustParseAddrPort("127.0.0.1:12001"), 12) != nil {
		t.Fatal("source binding")
	}
	if s.Handle(packet(protocol.Poll, id, 2, 1000, protocol.PollPayload{}), addr, 12) != nil {
		t.Fatal("future tick")
	}
	s.Handle(packet(protocol.Poll, id, 2, 100, protocol.PollPayload{}), addr, 300)
	s.Advance(311)
	if s.manual.Hold || len(r.events) != 2 || r.events[1].Reason != "manual_expired" {
		t.Fatal("poll renewed manual", r.events)
	}
	r.busy = true
	p := packet(protocol.Mission, id, 1, 311, protocol.MissionPayload{Op: 255, Args: "ab"})
	ack := s.Handle(p, addr, 312)
	if ack == nil {
		t.Fatal("mission")
	}
	r.busy = false
	retry := s.Handle(p, addr, 313)
	if string(ack.Payload) != string(retry.Payload) || len(r.events) != 2 {
		t.Fatal("BUSY must be cached")
	}
	p.Payload, _ = protocol.JSON(protocol.MissionPayload{Op: 1})
	if s.Handle(p, addr, 314) != nil {
		t.Fatal("conflicting sequence")
	}
	if s.Handle(packet(protocol.Poll, id, 3, 10, protocol.PollPayload{}), addr, 400) != nil {
		t.Fatal("stale tick")
	}
}
func TestHelloCannotTakeover(t *testing.T) {
	s := NewServer(&recording{ok: true}, nil)
	id := activate(t, s, 0)
	w := s.Handle(packet(protocol.Hello, protocol.SessionID{}, 0, 0, protocol.HelloPayload{Nonce: strings.Repeat("cd", 16)}), addr, 100)
	if w == nil {
		t.Fatal("challenge")
	}
	if s.Handle(packet(protocol.Poll, w.Session, 2, 100, protocol.PollPayload{}), addr, 101) != nil || s.session != id {
		t.Fatal("takeover")
	}
	s.Advance(2000)
	if s.Handle(packet(protocol.Poll, w.Session, 2, 2000, protocol.PollPayload{}), addr, 2000) != nil {
		t.Fatal("expired challenge")
	}
}
func TestJournalExclusiveAndFailure(t *testing.T) {
	path := filepath.Join(t.TempDir(), "events")
	j, e := NewJournal(path)
	if e != nil {
		t.Fatal(e)
	}
	if _, e = NewJournal(path); e == nil {
		t.Fatal("overwrite")
	}
	info, _ := os.Stat(path)
	if info.Mode().Perm() != 0600 {
		t.Fatal(info.Mode())
	}
	j.Mission(Event{Kind: "mission", BenchOnly: true})
	if e = j.Close(); e != nil {
		t.Fatal(e)
	}
	b, _ := os.ReadFile(path)
	if !strings.Contains(string(b), "mission") {
		t.Fatal("not drained")
	}
	r := &recording{ok: false}
	s := NewUnpausedBenchServer(r, nil)
	id := activate(t, s, 0)
	a := s.Handle(packet(protocol.Manual, id, 1, 0, protocol.ManualPayload{Hold: true}), addr, 1)
	var receipt protocol.Receipt
	protocol.DecodeJSON(a.Payload, &receipt)
	if receipt.Status != "BUSY" || s.manual.Hold {
		t.Fatal("failed writer accepted")
	}
}
func TestSourceNormalizationAndHTTP(t *testing.T) {
	fixture := `{"source":"camera","ready":true,"frame_age_ms":10,"phase":"search","goal_color":"red","metrics":{"fps":12},"flight_telemetry":{"coordinates":{"target":{"label":"red","score":0.9,"box_px":[1,2,3,4],"body_xyz_m":[1,2,3],"yaw_err_deg":2,"age_ms":10},"avoid":{"label":"blue","score":0.8,"box_px":[4,5,6,7],"body_xyz_m":[3,2,1]}},"mapping_status":{"lens_calibrated":true,"mount_calibrated":false,"mount_pose_estimated":true},"outgoing":{"draft_packet":{"seq":10,"intent":"TRACK"}}}}`
	v := Normalize([]byte(fixture))
	if !v.Ready || v.Target == nil || v.Target.Box == nil || v.Avoid == nil || v.FrameSequence == nil {
		t.Fatalf("bad normalization %+v", v)
	}
	if v.MountPoseEstimated == nil || !*v.MountPoseEstimated || v.MountCalibrated == nil || *v.MountCalibrated {
		t.Fatal("estimated mount provenance lost", v)
	}
	s := NewServer(&recording{ok: true}, nil)
	s.Source = &Source{vision: v, fetched: time.Now()}
	raw, _ := json.Marshal(s.telemetry(0))
	if len(raw) > protocol.MaxPayload {
		t.Fatal("normal full snapshot exceeds payload", len(raw))
	}
	s.Source.fetched = time.Now().Add(-3 * time.Second)
	stale := s.Source.Snapshot(time.Now())
	if stale.Ready || stale.Target != nil || stale.Avoid != nil {
		t.Fatal("stale geometry")
	}
	for _, u := range []string{"http://example.com/state", "http://0.0.0.0/state", "https://127.0.0.1/state"} {
		if _, e := NewSource(u); e == nil {
			t.Fatal("unsafe URL")
		}
	}
	srv := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) { w.Write([]byte(fixture)) }))
	defer srv.Close()
	src, e := NewSource(srv.URL)
	if e != nil {
		t.Fatal(e)
	}
	src.Fetch(context.Background())
	if !src.Snapshot(time.Now()).Ready {
		t.Fatal("fetch")
	}
	oversize := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) { w.Write([]byte(strings.Repeat("x", 2*1024*1024+1))) }))
	defer oversize.Close()
	src, _ = NewSource(oversize.URL)
	src.Fetch(context.Background())
	if v := src.Snapshot(time.Now()); v.Error != "size_limit" || v.Target != nil {
		t.Fatal("oversize", v)
	}
	if v := Normalize([]byte(`{"frame_seq":7,"age_ms":12}`)); v.Ready || v.Target != nil || v.FrameSequence == nil {
		t.Fatal("preview fabricated perception")
	}
}
func TestUDPLocalhost(t *testing.T) {
	conn, e := Listen("127.0.0.1", 0)
	if e != nil {
		t.Fatal(e)
	}
	defer conn.Close()
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan error, 1)
	key := make([]byte, 32)
	go func() { done <- NewServer(&recording{ok: true}, nil).Serve(ctx, conn, key) }()
	client, e := net.DialUDP("udp", nil, conn.LocalAddr().(*net.UDPAddr))
	if e != nil {
		t.Fatal(e)
	}
	defer client.Close()
	exchange := func(p protocol.Packet) protocol.Packet {
		t.Helper()
		wire, e := protocol.Marshal(key, p)
		if e != nil {
			t.Fatal(e)
		}
		client.SetDeadline(time.Now().Add(time.Second))
		client.Write(wire)
		b := make([]byte, protocol.MaxDatagram+1)
		n, e := client.Read(b)
		if e != nil {
			t.Fatal(e)
		}
		out, e := protocol.Unmarshal(key, b[:n])
		if e != nil {
			t.Fatal(e)
		}
		return out
	}
	w := exchange(packet(protocol.Hello, protocol.SessionID{}, 0, 0, protocol.HelloPayload{Nonce: strings.Repeat("01", 16)}))
	reply := exchange(packet(protocol.Poll, w.Session, 1, w.TickMS, protocol.PollPayload{}))
	if reply.Kind != protocol.TelemetryReply {
		t.Fatal("telemetry")
	}
	cancel()
	if e := <-done; e != nil {
		t.Fatal(e)
	}
}

func TestBoundedQueuesAndWriterFailure(t *testing.T) {
	j := &Journal{missions: make(chan Event, 16), manual: make(chan Event, 1)}
	j.healthy.Store(true)
	for i := 0; i < 16; i++ {
		if !j.Mission(Event{Sequence: uint64(i)}) {
			t.Fatal("early full")
		}
	}
	if j.Mission(Event{}) {
		t.Fatal("mission queue unbounded")
	}
	j.Manual(Event{Sequence: 1})
	j.Manual(Event{Sequence: 2})
	if len(j.manual) != 1 || (<-j.manual).Sequence != 2 {
		t.Fatal("manual must keep latest only")
	}
	disk, e := NewJournal(filepath.Join(t.TempDir(), "failed"))
	if e != nil {
		t.Fatal(e)
	}
	disk.file.Close()
	disk.Mission(Event{Kind: "test"})
	deadline := time.Now().Add(time.Second)
	for disk.Healthy() && time.Now().Before(deadline) {
		time.Sleep(time.Millisecond)
	}
	if disk.Healthy() || disk.Mission(Event{}) || disk.Manual(Event{}) {
		t.Fatal("writer failure must reject commands")
	}
	if disk.Close() == nil {
		t.Fatal("writer failure lost")
	}
}
func TestSourceFailureClearsPriorGeometry(t *testing.T) {
	fail := false
	srv := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if fail {
			http.Error(w, "error", 500)
			return
		}
		w.Write([]byte(`{"ready":true,"frame_age_ms":1,"flight_telemetry":{"coordinates":{"target":{"label":"red"}}}}`))
	}))
	defer srv.Close()
	s, _ := NewSource(srv.URL)
	s.Fetch(context.Background())
	if !s.Snapshot(time.Now()).Ready {
		t.Fatal("initial")
	}
	fail = true
	s.Fetch(context.Background())
	v := s.Snapshot(time.Now())
	if v.Ready || v.Target != nil || v.Error != "source_error" {
		t.Fatal("source failure retained geometry")
	}
}

func TestSafetyEpochLatchSessionAndReplay(t *testing.T) {
	r := &recording{ok: true}
	s := NewUnpausedBenchServer(r, nil)
	id := activate(t, s, 10)
	safety := func(seq, tick uint64, action string, epoch uint64) *protocol.Packet {
		return s.Handle(packet(protocol.Safety, id, seq, tick, protocol.SafetyPayload{Action: action, Epoch: epoch}), addr, tick)
	}
	s.Handle(packet(protocol.Manual, id, 1, 10, protocol.ManualPayload{Hold: true, Forward: .5}), addr, 10)
	stop := safety(1, 11, "stop", 0)
	if stop == nil || s.manual.Hold || s.epoch != 1 {
		t.Fatal("stop failed")
	}
	// Higher manual sequence cannot defeat the epoch barrier.
	ack := s.Handle(packet(protocol.Manual, id, 100, 11, protocol.ManualPayload{Hold: true, Forward: .8}), addr, 12)
	var receipt protocol.Receipt
	protocol.DecodeJSON(ack.Payload, &receipt)
	if receipt.Status != protocol.StatusRejected || s.manual.Hold {
		t.Fatal("pre-stop hold restored")
	}
	estop := safety(2, 13, "estop", 1)
	if estop == nil || !s.estop || s.epoch != 2 {
		t.Fatal("estop failed")
	}
	mission := s.Handle(packet(protocol.Mission, id, 1, 13, protocol.MissionPayload{Epoch: 2, Op: 1}), addr, 14)
	protocol.DecodeJSON(mission.Payload, &receipt)
	if receipt.Status != protocol.StatusRejected {
		t.Fatal("latched mission accepted")
	}
	reset := packet(protocol.Safety, id, 3, 15, protocol.SafetyPayload{Action: "reset", Epoch: 2})
	s.Handle(reset, addr, 15)
	if s.estop || s.manual.Hold || s.epoch != 3 {
		t.Fatal("reset resumed hold")
	}
	safety(4, 16, "estop", 3)
	s.Handle(reset, addr, 17)
	if !s.estop || s.epoch != 4 {
		t.Fatal("delayed reset cleared latch")
	}
	s.Advance(2016)
	id = activate(t, s, 2017)
	if !s.estop || s.epoch != 4 {
		t.Fatal("session churn cleared latch")
	}
	// Fresh-sequence reset with an old epoch also cannot clear a newer latch.
	safety(1, 2018, "reset", 2)
	if !s.estop {
		t.Fatal("old epoch reset")
	}
}

func TestSafetyInhibitsWithFailedJournal(t *testing.T) {
	r := &recording{ok: true}
	s := NewUnpausedBenchServer(r, nil)
	id := activate(t, s, 10)
	s.Handle(packet(protocol.Manual, id, 1, 10, protocol.ManualPayload{Hold: true}), addr, 10)
	r.ok = false
	p := packet(protocol.Safety, id, 1, 11, protocol.SafetyPayload{Action: "estop"})
	out := s.Handle(p, addr, 11)
	var receipt protocol.Receipt
	protocol.DecodeJSON(out.Payload, &receipt)
	if !s.estop || s.manual.Hold || receipt.Status != protocol.StatusBusy {
		t.Fatal("journal failure prevented inhibition")
	}
	r.ok = true
	replay := s.Handle(p, addr, 12)
	if string(replay.Payload) != string(out.Payload) {
		t.Fatal("safety BUSY not terminal")
	}
	r.ok = false
	s.Handle(packet(protocol.Safety, id, 2, 13, protocol.SafetyPayload{Action: "reset", Epoch: 1}), addr, 13)
	if !s.estop {
		t.Fatal("unrecorded reset cleared latch")
	}
}

func TestPauseLatchRequiresRecordedResumeAndSurvivesSessions(t *testing.T) {
	r := &recording{ok: true}
	s := NewUnpausedBenchServer(r, nil)
	id := activate(t, s, 10)
	send := func(seq, now uint64, action string, epoch uint64) protocol.Receipt {
		t.Helper()
		out := s.Handle(packet(protocol.Safety, id, seq, now, protocol.SafetyPayload{Action: action, Epoch: epoch}), addr, now)
		var receipt protocol.Receipt
		if out == nil || protocol.DecodeJSON(out.Payload, &receipt) != nil {
			t.Fatal("missing receipt")
		}
		return receipt
	}
	r.ok = false
	pause := send(1, 11, "pause", 0)
	if !pause.BenchPaused || pause.Status != protocol.StatusBusy || s.epoch != 1 {
		t.Fatal("failed journal prevented pause", pause)
	}
	r.ok = true
	// Matching current epoch still cannot drive through the persistent latch.
	out := s.Handle(packet(protocol.Manual, id, 1, 12, protocol.ManualPayload{Epoch: 1, Hold: true, Up: 1}), addr, 12)
	var ack protocol.Receipt
	protocol.DecodeJSON(out.Payload, &ack)
	if ack.Status != protocol.StatusRejected || s.manual.Hold {
		t.Fatal("paused manual accepted", ack)
	}
	s.Advance(2012)
	id = activate(t, s, 2013)
	if !s.telemetry(2013).BenchPaused {
		t.Fatal("session cleared pause")
	}
	if got := send(1, 2014, "resume", 0); got.Status != protocol.StatusRejected || !got.BenchPaused {
		t.Fatal("old epoch resumed", got)
	}
	r.ok = false
	if got := send(2, 2015, "resume", 1); got.Status != protocol.StatusBusy || !got.BenchPaused {
		t.Fatal("unrecorded resume", got)
	}
	r.ok = true
	if got := send(3, 2016, "estop", 1); !got.BenchEstop || !got.BenchPaused {
		t.Fatal(got)
	}
	if got := send(4, 2017, "resume", 2); got.Status != protocol.StatusRejected || !got.BenchEstop || !got.BenchPaused {
		t.Fatal("resume bypassed estop", got)
	}
	if got := send(5, 2018, "reset", 2); got.BenchEstop || !got.BenchPaused {
		t.Fatal("reset cleared pause", got)
	}
	if got := send(6, 2019, "resume", 3); got.Status != protocol.StatusQueued || got.BenchPaused || s.epoch != 4 || s.manual.Hold {
		t.Fatal("fresh resume", got)
	}
	// Delayed pre-pause held input remains invalid after Resume.
	out = s.Handle(packet(protocol.Manual, id, 2, 2020, protocol.ManualPayload{Epoch: 0, Hold: true, Forward: 1}), addr, 2020)
	protocol.DecodeJSON(out.Payload, &ack)
	if ack.Status != protocol.StatusRejected || s.manual.Hold {
		t.Fatal("old held input replayed")
	}
	send(7, 2021, "pause", 4)
	if got := send(8, 2022, "resume", 4); got.Status != protocol.StatusRejected || !got.BenchPaused {
		t.Fatal("old resume undid newer pause", got)
	}
}

func TestEmergencyCutoffAlsoLatchesPauseUntilSeparateResume(t *testing.T) {
	s := NewUnpausedBenchServer(&recording{ok: true}, nil)
	id := activate(t, s, 10)
	out := s.Handle(packet(protocol.Safety, id, 1, 10, protocol.SafetyPayload{Action: "estop", Epoch: 0}), addr, 11)
	var ack protocol.Receipt
	if out == nil || protocol.DecodeJSON(out.Payload, &ack) != nil || !ack.BenchEstop || !ack.BenchPaused {
		t.Fatal("emergency did not suspend input", ack)
	}
	out = s.Handle(packet(protocol.Safety, id, 2, 11, protocol.SafetyPayload{Action: "reset", Epoch: 1}), addr, 12)
	protocol.DecodeJSON(out.Payload, &ack)
	if ack.BenchEstop || !ack.BenchPaused {
		t.Fatal("reset resumed input", ack)
	}
}

func TestSafetyTowardStopAcceptsStaleOwnerEpoch(t *testing.T) {
	for _, action := range []string{"estop", "pause", "stop", "disarm"} {
		t.Run(action, func(t *testing.T) {
			s := NewUnpausedBenchServer(&recording{ok: true}, nil)
			s.epoch = 3
			id := activate(t, s, 10)
			req := packet(protocol.Safety, id, 1, 11, protocol.SafetyPayload{Action: action, Epoch: 1})
			if out := s.Handle(req, netip.MustParseAddrPort("127.0.0.1:12001"), 11); out != nil || s.paused {
				t.Fatal("non-owner could stop the session")
			}
			out := s.Handle(req, addr, 11)
			var ack protocol.Receipt
			if out == nil || protocol.DecodeJSON(out.Payload, &ack) != nil || ack.Status != protocol.StatusQueued ||
				!ack.BenchPaused || ack.BenchEstop != (action == "estop") || ack.Epoch != 4 {
				t.Fatal("stale epoch blocked owner safety action", ack)
			}
		})
	}
}

func TestControllerOnlyEstopBlocksResumeAndCanBeReset(t *testing.T) {
	s := NewServer(&recording{ok: true}, nil)
	d := newMotorDevice(false)
	d.flags = E3EstopLatched
	link, err := newMotorLink(d)
	if err != nil {
		t.Fatal(err)
	}
	defer link.Close()
	s.Motor = link
	id := activate(t, s, 10)
	link.cycle(time.Now())
	<-d.writes
	if !link.ESPEstopped() || s.estop {
		t.Fatal("controller-only E-stop was not reported independently")
	}
	safety := func(seq uint64, action string, epoch uint64) protocol.Receipt {
		t.Helper()
		out := s.Handle(packet(protocol.Safety, id, seq, 10+seq, protocol.SafetyPayload{Action: action, Epoch: epoch}), addr, 10+seq)
		var ack protocol.Receipt
		if out == nil || protocol.DecodeJSON(out.Payload, &ack) != nil {
			t.Fatal("missing receipt", action)
		}
		return ack
	}
	if got := safety(1, "resume", 1); got.Status != protocol.StatusRejected || !got.BenchPaused {
		t.Fatal("Resume bypassed controller E-stop", got)
	}
	if got := safety(2, "reset", 0); got.Status != protocol.StatusRejected {
		t.Fatal("old epoch cleared controller E-stop", got)
	}
	if got := safety(3, "reset", 1); got.Status != protocol.StatusQueued || got.BenchEstop || !got.BenchPaused {
		t.Fatal("controller-only reset was rejected or unpaused the link", got)
	}
	if got := safety(4, "resume", 2); got.Status != protocol.StatusRejected {
		t.Fatal("Resume cleared PAUSE before the controller acknowledged Reset", got)
	}
	link.cycle(time.Now())
	frame := <-d.writes
	if link.ESPEstopped() || frame[12] != ESPPause || frame[13] != E1ResetEstop {
		t.Fatalf("RESET_ESTOP did not clear the controller latch: %x", frame)
	}
	if got := safety(5, "resume", 2); got.Status != protocol.StatusQueued || got.BenchPaused {
		t.Fatal("separate Resume failed after controller reset", got)
	}
}

func TestConnectedAutoPollKeepsSummaryWhenFullGeometryExceedsPayload(t *testing.T) {
	value := .12345678901234567
	age, frame, flag := 12., uint64(1234567), true
	phase, goal, intent := "goal", "blue", "TRACK"
	box, body := [4]float64{value, value, value, value}, [3]float64{value, value, value}
	target := protocol.Target{Label: "red_balloon", Score: &value, Box: &box, BodyM: &body,
		YawDeg: &value, ElevM: &value, TravelM: &value, AgeMS: &age}
	avoid := target
	avoid.Label = "blue_balloon"
	vision := protocol.Vision{Source: "camera", Ready: true, AgeMS: &age, FrameSequence: &frame,
		Phase: &phase, GoalColor: &goal, Intent: &intent, Fan: &flag, Target: &target, Avoid: &avoid, FPS: &value,
		LensCalibrated: &flag, MountCalibrated: &flag, RangeQualified: true}
	src := &Source{vision: vision, fetched: time.Now()}
	s := NewUnpausedBenchServer(&recording{ok: true}, src)
	d := newMotorDevice(false)
	link, err := newMotorLink(d)
	if err != nil {
		t.Fatal(err)
	}
	defer link.Close()
	s.Motor = link
	id := activate(t, s, 10)
	s.mode, s.autoConsented, s.epoch = "auto", true, 123
	s.manual = protocol.ManualState{Received: true, Sequence: frame, Hold: true, Axes: &box}
	s.mission = &protocol.MissionState{Sequence: frame, Status: protocol.StatusQueued}
	battery := 12.6
	motorAge := uint16(37)
	link.status = &protocol.ESPStatus{
		Connected: true, Mode: "auto", Owner: "vision", Armed: true, VisionFresh: true, PhysicalEnable: true,
		E1AgeMS: &motorAge, E2AgeMS: &motorAge, LastE1Seq: 65533, LastE2Seq: 65534, AckMagic: "E2", AckSeq: 65534,
		AckResult: "APPLIED", RejectReason: "NONE", BatteryV: &battery,
	}
	link.statusAt = time.Now()
	link.busErrors, link.lastError = 123456, "E3 read after E2"
	req := packet(protocol.Poll, id, 2, 11, protocol.PollPayload{AutoEpoch: &s.epoch})
	full := response(protocol.TelemetryReply, req, 11, s.telemetry(11))
	if full == nil {
		t.Fatal("fixture did not serialize")
	}
	if len(full.Payload) <= protocol.MaxPayload {
		t.Fatal("fixture did not exercise payload fallback", len(full.Payload))
	}
	out := s.Handle(req, addr, 11)
	if out == nil {
		t.Fatal("missing telemetry")
	}
	if _, err := protocol.Marshal(make([]byte, 32), *out); err != nil {
		t.Fatalf("trimmed telemetry does not fit %d bytes: %d (%v)", protocol.MaxPayload, len(out.Payload), err)
	}
	var got protocol.Telemetry
	if err := protocol.DecodeJSON(out.Payload, &got); err != nil {
		t.Fatal(err)
	}
	if got.Vision.Error != "" || !got.Vision.Ready || got.Vision.AgeMS == nil ||
		got.Vision.Intent == nil || *got.Vision.Intent != intent || got.Vision.Phase == nil || *got.Vision.Phase != phase ||
		got.Vision.FPS == nil || *got.Vision.FPS != .123 || got.Mission == nil || *got.Mission != *s.mission ||
		got.Manual.Axes == nil || *got.Manual.Axes != ([4]float64{.123, .123, .123, .123}) ||
		s.manual.Axes == nil || *s.manual.Axes != box || !got.ESPConnected || !got.AutoActive || got.ESPStatus == nil {
		t.Fatalf("trimmed telemetry lost status (%d bytes): %s", len(out.Payload), out.Payload)
	}
	wantESP, _ := link.snapshot(time.Now())
	wantESP.AgeMS = got.ESPStatus.AgeMS
	wantJSON, _ := protocol.JSON(wantESP)
	gotJSON, _ := protocol.JSON(got.ESPStatus)
	if string(wantJSON) != string(gotJSON) {
		t.Fatalf("controller status changed: got %s, want %s", gotJSON, wantJSON)
	}
	for _, pair := range [][2]*protocol.Target{{got.Vision.Target, &target}, {got.Vision.Avoid, &avoid}} {
		gotJSON, _ := protocol.JSON(pair[0])
		rounded := .123
		want := protocol.Target{Label: pair[1].Label, Score: &rounded, YawDeg: &rounded,
			ElevM: &rounded, TravelM: &rounded, AgeMS: &age}
		wantJSON, _ := protocol.JSON(want)
		if string(wantJSON) != string(gotJSON) || pair[1].Box == nil || pair[1].BodyM == nil {
			t.Fatalf("target summary or source geometry changed: got %s, want %s", gotJSON, wantJSON)
		}
	}
	// The connected status now retains the owner and acknowledgement in the
	// fallback payload as well.
	if headroom := protocol.MaxPayload - len(out.Payload); headroom < 24-len(", vision, APPLIED") {
		t.Fatalf("only %d bytes of telemetry headroom", headroom)
	} else {
		t.Logf("full payload %d bytes, reduced payload %d bytes, headroom %d bytes", len(full.Payload), len(out.Payload), headroom)
	}
}

func TestWorstCaseDiagnosticsTelemetryKeepsVision(t *testing.T) {
	sequence := uint64(1234567)
	value, age, flag, temp := .12345678901234567, 299.123456, true, 83.125
	phase, goal, intent := "balloon", "orange", "TRACK"
	box, body := [4]float64{value, value, value, value}, [3]float64{value, value, value}
	axes := [4]float64{-.12345678901234567, -.12345678901234567, -.12345678901234567, -.12345678901234567}
	target := protocol.Target{Label: "orange_goal", Score: &value, Box: &box, BodyM: &body,
		YawDeg: &value, ElevM: &value, TravelM: &value, AgeMS: &age}
	avoid := target
	avoid.Label = "green_balloon"
	source := &Source{fetched: time.Now(), temp: &temp, vision: protocol.Vision{
		Source: "camera", Ready: true, AgeMS: &age, FrameSequence: &sequence, Phase: &phase, GoalColor: &goal,
		Intent: &intent, Fan: &flag, Target: &target, Avoid: &avoid, FPS: &value,
		LensCalibrated: &flag, MountCalibrated: &flag, RangeQualified: true,
	}}
	link, err := newMotorLink(newMotorDevice(false))
	if err != nil {
		t.Fatal(err)
	}
	defer link.Close()
	wireAge, battery := uint16(65534), 25.4
	diag := protocol.ESPDiag{
		OK: true, AgeMS: 9999, Rev: 1, Build: "dry_run", Airframe: "legacy", ESC: "3d", IMU: "retry",
		GPR: &[3]float64{-3276.7, -180.1, -180.1}, Motors: [4]int16{-1000, -1000, -1000, -1000},
		ArmMS: 2550, UptimeS: 65535, Errors: math.MaxUint64,
	}
	link.status = &protocol.ESPStatus{
		Connected: true, Mode: "manual", Owner: "remote_manual", E1AgeMS: &wireAge, E2AgeMS: &wireAge,
		LastE1Seq: 65535, LastE2Seq: 65535, AckMagic: "E2", AckSeq: 65535,
		AckResult: "REJECTED", RejectReason: "CONTROLLER_GATE", BatteryV: &battery, Diag: &diag,
	}
	link.statusAt = time.Now()
	link.busErrors, link.lastError = 123456, "E3 read after E2"
	s := NewUnpausedBenchServer(&recording{ok: true}, source)
	s.Motor = link
	id := activate(t, s, 1000)
	s.epoch = 123
	s.manual = protocol.ManualState{Received: true, Sequence: sequence, Hold: true, Axes: &axes}
	s.manualAt = 1000
	s.mission = &protocol.MissionState{Sequence: sequence, Status: protocol.StatusQueued}
	link.faultHold = true
	req := packet(protocol.Poll, id, 2, 1299, protocol.PollPayload{})
	full := response(protocol.TelemetryReply, req, 1299, s.telemetry(1299))
	out := s.Handle(req, addr, 1299)
	if full == nil || len(full.Payload) <= protocol.MaxPayload || out == nil {
		t.Fatal("fixture did not exercise telemetry trimming")
	}
	t.Logf("full diagnostics fixture %d B, sent %d B of %d B", len(full.Payload), len(out.Payload), protocol.MaxPayload)
	if _, err := protocol.Marshal(make([]byte, 32), *out); err != nil {
		t.Fatalf("poll did not fit: %v (%s)", err, out.Payload)
	}
	var got protocol.Telemetry
	if err := protocol.DecodeJSON(out.Payload, &got); err != nil {
		t.Fatal(err)
	}
	if !got.Vision.Ready || got.Vision.Error != "" || got.Vision.Target == nil || got.Vision.Target.Label != target.Label ||
		got.Manual.Axes == nil || got.ESPStatus == nil ||
		got.ControllerStatus != "esp manual, remote_manual, REJECTED, input_reset_required=true" {
		t.Fatalf("poll lost required telemetry: %s", out.Payload)
	}
	if (got.ESPStatus.Diag != nil && got.ESPStatus.Diag.GPR != nil) || link.status.Diag.GPR == nil {
		t.Fatal("expected to trim GPR without altering the stored diagnostics")
	}
}

func TestAutoConsentFailsClosed(t *testing.T) {
	for _, tc := range []struct {
		name      string
		consentAt uint64
		cutoff    uint64
		withdraw  bool
	}{
		{"initial_deadline", 0, 320, false},
		{"renewal_deadline", 25, 625, false},
		{"explicit_withdrawal", 25, 30, true},
	} {
		t.Run(tc.name, func(t *testing.T) {
			s := NewServer(&recording{ok: true}, nil)
			id := activate(t, s, 1)
			s.Handle(packet(protocol.Safety, id, 1, 10, protocol.SafetyPayload{Action: "resume", Epoch: s.epoch}), addr, 10)
			current := s.epoch
			mode := packet(protocol.Mode, id, 1, 20, protocol.ModePayload{Mode: "auto", Epoch: current})
			out := s.Handle(mode, addr, 20)
			var receipt protocol.Receipt
			if out == nil || protocol.DecodeJSON(out.Payload, &receipt) != nil || receipt.Mode != "auto" ||
				receipt.Epoch != current+1 || receipt.Status != protocol.StatusQueued {
				t.Fatal("AUTO request failed", receipt)
			}
			if replay := s.Handle(mode, addr, 21); replay == nil || string(out.Payload) != string(replay.Payload) {
				t.Fatal("duplicate Mode receipt changed safety epoch")
			}
			if tc.consentAt != 0 {
				p := packet(protocol.Poll, id, 2, tc.consentAt, protocol.PollPayload{AutoEpoch: &receipt.Epoch})
				s.Handle(p, addr, tc.consentAt)
			}
			s.Advance(tc.cutoff - 1)
			if s.mode != "auto" || s.autoConsented != (tc.consentAt != 0) || s.paused {
				t.Fatal("AUTO disabled too early")
			}
			if tc.withdraw {
				p := packet(protocol.Poll, id, 3, tc.cutoff, protocol.PollPayload{})
				s.Handle(p, addr, tc.cutoff)
			}
			s.Advance(tc.cutoff)
			if s.mode != "manual" || !s.paused || s.autoConsented || s.epoch != receipt.Epoch+1 {
				t.Fatal("expired or withdrawn consent left AUTO active")
			}
		})
	}
}

func TestModeSafetyTakeoverSurvivesJournalFailure(t *testing.T) {
	r := &recording{ok: true}
	s := NewServer(r, nil)
	id := activate(t, s, 1)
	s.Handle(packet(protocol.Safety, id, 1, 5, protocol.SafetyPayload{Action: "resume", Epoch: s.epoch}), addr, 5)
	s.Handle(packet(protocol.Manual, id, 1, 9, protocol.ManualPayload{Epoch: s.epoch, Forward: .2, Hold: true}), addr, 9)
	out := s.Handle(packet(protocol.Mode, id, 1, 10, protocol.ModePayload{Mode: "auto", Epoch: s.epoch}), addr, 10)
	var receipt protocol.Receipt
	if out == nil || protocol.DecodeJSON(out.Payload, &receipt) != nil || receipt.Status != protocol.StatusRejected || !s.manual.Hold {
		t.Fatal("held input should reject AUTO", receipt)
	}
	s.Handle(packet(protocol.Manual, id, 2, 11, protocol.ManualPayload{Epoch: s.epoch}), addr, 11)
	s.Handle(packet(protocol.Mode, id, 2, 12, protocol.ModePayload{Mode: "auto", Epoch: s.epoch}), addr, 12)
	if s.mode != "auto" {
		t.Fatal("did not enter pending AUTO")
	}
	before := s.epoch
	r.busy = true // Fail enqueue without making the recorder unhealthy before Handle.
	out = s.Handle(packet(protocol.Mode, id, 3, 13, protocol.ModePayload{Mode: "manual", Epoch: 1}), addr, 13)
	if out == nil || protocol.DecodeJSON(out.Payload, &receipt) != nil || receipt.Status != protocol.StatusBusy ||
		s.mode != "manual" || s.paused || s.epoch != before+1 {
		t.Fatal("failed journal blocked safety-class MANUAL", receipt)
	}
	out = s.Handle(packet(protocol.Safety, id, 2, 14, protocol.SafetyPayload{Action: "disarm", Epoch: 1}), addr, 14)
	if out == nil || protocol.DecodeJSON(out.Payload, &receipt) != nil || !s.paused || s.disarmEpoch != s.epoch {
		t.Fatal("failed journal blocked disarm", receipt)
	}
}
