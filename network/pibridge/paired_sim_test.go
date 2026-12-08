//go:build paired_sim

// From network, run go test -race -tags paired_sim ./pibridge -run '^TestPairedPiXIAO$'.
// Append -args -paired-sketch /path/to/host to use a prebuilt dry-run sketch.
package pibridge

import (
	"context"
	"encoding/binary"
	"errors"
	"flag"
	"io"
	"net"
	"net/http"
	"net/http/httptest"
	"os"
	"os/exec"
	"path/filepath"
	"strings"
	"sync"
	"sync/atomic"
	"testing"
	"time"

	"dtr.local/link/laptop"
	"dtr.local/link/protocol"
)

var pairedFourFanSketch = flag.String("paired-4fan-sketch", "", "path to a four-fan dry-run sketch matching the test's ESC profile")
var pairedSketch = flag.String("paired-sketch", "", "path to an already-built compatible dry-run sketch")

type pairedBusFault uint32

const (
	pairedBusOK pairedBusFault = iota
	pairedBusOffline
	pairedBusBadCRC
	pairedBusOldAck
)

// Owns the subprocess transaction from command to response. Fault injection
// sits on the Pi side of the shim, so direct reads can inspect what the sketch
// really produced even when the worker can't see an acknowledgement.
type pairedBus struct {
	mu     sync.Mutex
	in     io.WriteCloser
	out    io.ReadCloser
	fault  atomic.Uint32
	oldAck atomic.Pointer[[FrameSize]byte]
	trace  func(writing bool, frame []byte)
}

func (b *pairedBus) Write(frame []byte) (int, error) {
	if pairedBusFault(b.fault.Load()) == pairedBusOffline {
		return 0, io.ErrClosedPipe
	}
	var ack [1]byte
	if err := b.exchange(append([]byte{'w'}, frame...), ack[:]); err != nil {
		return 0, err
	}
	if ack[0] != 'w' {
		return 0, io.ErrUnexpectedEOF
	}
	if b.trace != nil {
		b.trace(true, frame)
	}
	return len(frame), nil
}

func (b *pairedBus) Read(frame []byte) (int, error) {
	fault := pairedBusFault(b.fault.Load())
	if fault == pairedBusOffline {
		return 0, io.ErrClosedPipe
	}
	if err := b.exchange([]byte{'r'}, frame); err != nil {
		return 0, err
	}
	switch fault {
	case pairedBusBadCRC:
		frame[FrameSize-1] ^= 1
	case pairedBusOldAck:
		copy(frame, b.oldAck.Load()[:])
	}
	if b.trace != nil {
		b.trace(false, frame)
	}
	return len(frame), nil
}

func (b *pairedBus) exchange(command, reply []byte) error {
	b.mu.Lock()
	defer b.mu.Unlock()
	n, err := b.in.Write(command)
	if err != nil {
		return err
	}
	if n != len(command) {
		return io.ErrShortWrite
	}
	_, err = io.ReadFull(b.out, reply)
	return err
}

func (b *pairedBus) Close() error {
	b.mu.Lock()
	defer b.mu.Unlock()
	return b.in.Close()
}

func buildPairedSketch(t *testing.T, extraFlags ...string) string {
	t.Helper()
	src := filepath.Join("..", "..", "firmware", "dtr_esp32_flight_driver", "test")
	binary := filepath.Join(t.TempDir(), "paired-sketch")
	cxx := os.Getenv("CXX")
	if cxx == "" {
		cxx = "c++"
	}
	args := []string{"-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wconversion", "-Wshadow", "-DDTR_BENCH_DRY_RUN=1"}
	args = append(args, extraFlags...)
	args = append(args, "-I", filepath.Join(src, "arduino_shim"), filepath.Join(src, "paired_sketch_host.cpp"), "-o", binary)
	cmd := exec.CommandContext(t.Context(), cxx, args...)
	if out, err := cmd.CombinedOutput(); err != nil {
		t.Fatalf("compile paired dry-run sketch: %v\n%s", err, out)
	}
	return binary
}

func pairedSketchExecutable(t *testing.T) string {
	t.Helper()
	if *pairedSketch != "" {
		path, err := filepath.Abs(*pairedSketch)
		if err != nil {
			t.Fatal(err)
		}
		return path
	}
	return buildPairedSketch(t, "-DDTR_AIRFRAME_4FAN=0", "-DDTR_ESC_3D_MODE=0")
}

func pairedFourFanExecutable(t *testing.T) string {
	t.Helper()
	if *pairedFourFanSketch != "" {
		path, err := filepath.Abs(*pairedFourFanSketch)
		if err != nil {
			t.Fatal(err)
		}
		return path
	}
	return buildPairedSketch(t, "-DDTR_AIRFRAME_4FAN=1", "-DDTR_ESC_3D_MODE=1")
}

func buildPairedFourFan1D(t *testing.T, extraFlags ...string) string {
	t.Helper()
	return buildPairedSketch(t, append([]string{"-DDTR_AIRFRAME_4FAN=1", "-DDTR_ESC_3D_MODE=0"}, extraFlags...)...)
}

func TestPairedAutoLaunchD9Cutoff(t *testing.T) {
	const search = `{
		"source":"camera","ready":true,"frame_age_ms":12,
		"flight_telemetry":{"outgoing":{
			"draft_packet":{"seq":103,"intent":"SEARCH","fan_request":false},
			"legacy_jsonl":"{\"v\":1,\"seq\":103,\"cmd\":\"SEARCH\",\"phase\":\"balloon\",\"fan\":false,\"target\":null}"
		}}
	}`
	source := newPairedSource(t, search)
	binary := buildPairedSketch(t, "-DDTR_AIRFRAME_4FAN=1", "-DDTR_ESC_3D_MODE=1", "-DDTR_TEST_AUTO_PLANT=1")
	s := startPairedSim(t, binary, source)
	s.assertFourFanProfile(t, false)
	client := s.connectPaused(t)
	s.safety(t, client, "resume")
	s.setEnable(t, true)
	s.awaitGround(t, client, "enabled MANUAL", func(telem protocol.Telemetry) bool {
		return pairedManual(telem) && telem.ESPStatus.PhysicalEnable
	})
	s.armNeutral(t, client)
	s.manual(t, client, protocol.ManualPayload{})
	s.awaitGround(t, client, "neutral armed before AUTO", func(telem protocol.Telemetry) bool {
		return pairedManual(telem) && telem.ESPStatus.Armed && !telem.ESPStatus.ManualFresh &&
			s.signedOutputs(t) == [4]int16{}
	})
	source.Fetch(s.ctx)
	auto := s.mode(t, client, "auto")
	s.awaitGround(t, client, "fresh SEARCH starts the four-fan launch with suction off", func(telem protocol.Telemetry) bool {
		esp := telem.ESPStatus
		if !telem.AutoActive || telem.ControlEpoch != auto.Epoch || esp == nil ||
			esp.Owner != "vision" || !esp.Armed || !esp.VisionFresh {
			return false
		}
		out := s.signedOutputs(t)
		return out[0] > 0 && out[1] == 0 && out[2] > 0 && out[3] == 0
	})
	s.setEnable(t, false)
	_, st := s.sketchStatus(t)
	if out := s.signedOutputs(t); out != [4]int16{} || st.Flags&(E3Armed|E3PhysicalEnable) != 0 {
		t.Fatalf("D9 failed to cut launch and disarm: outputs=%v status=%+v", out, st)
	}
}

func (s *pairedSim) assertFourFanProfile(t *testing.T, oneWay bool) {
	t.Helper()
	want := byte('3')
	if oneWay {
		want = '1'
	}
	var profile [1]byte
	if err := s.bus.exchange([]byte{'p'}, profile[:]); err != nil || profile[0] != want {
		t.Fatalf("expected four-fan ESC profile %cD: profile=%q err=%v", want, profile, err)
	}
}

func (s *pairedSim) signedOutputs(t *testing.T) [4]int16 {
	t.Helper()
	raw := s.sketchOutputs(t)
	return [4]int16{int16(raw[0]), int16(raw[1]), int16(raw[2]), int16(raw[3])}
}

func newPairedSource(t *testing.T, fixture string) *Source {
	t.Helper()
	server := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		_, _ = io.WriteString(w, fixture)
	}))
	t.Cleanup(server.Close)
	source, err := NewSource(server.URL)
	if err != nil {
		t.Fatal(err)
	}
	return source
}

type pairedSim struct {
	ctx      context.Context
	bus      *pairedBus
	endpoint string
	key      [32]byte
}

func startPairedSim(t *testing.T, binary string, source *Source) *pairedSim {
	t.Helper()
	return startPairedSimWithTrace(t, binary, source, 12*time.Second, nil)
}

func startPairedSimWithTrace(t *testing.T, binary string, source *Source, timeout time.Duration,
	trace func(writing bool, frame []byte)) *pairedSim {
	t.Helper()
	// The wall-clock guard also kills the subprocess if its pipe gets stuck.
	ctx, cancel := context.WithTimeout(context.Background(), timeout)
	t.Cleanup(cancel)
	cmd := exec.CommandContext(ctx, binary)
	cmd.Stderr = os.Stderr
	in, err := cmd.StdinPipe()
	if err != nil {
		t.Fatal(err)
	}
	out, err := cmd.StdoutPipe()
	if err != nil {
		t.Fatal(err)
	}
	if err := cmd.Start(); err != nil {
		t.Fatal(err)
	}
	bus := &pairedBus{in: in, out: out, trace: trace}
	t.Cleanup(func() {
		_ = bus.Close()
		if err := cmd.Wait(); err != nil {
			t.Errorf("paired sketch process: %v", err)
		}
	})
	link, err := newMotorLink(bus)
	if err != nil {
		t.Fatal(err)
	}
	journal, err := NewJournal(filepath.Join(t.TempDir(), "pi.jsonl"))
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() {
		if err := journal.Close(); err != nil {
			t.Error(err)
		}
	})
	conn, err := Listen("127.0.0.1", 0)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { _ = conn.Close() })
	server := NewServer(journal, source)
	server.Motor = link
	sim := &pairedSim{ctx: ctx, bus: bus, endpoint: conn.LocalAddr().String()}
	serverCtx, stop := context.WithCancel(ctx)
	done := make(chan error, 1)
	go func() { done <- server.Serve(serverCtx, conn, sim.key[:]) }()
	t.Cleanup(func() {
		stop()
		if err := <-done; err != nil {
			t.Error(err)
		}
		if err := link.Close(); err != nil {
			t.Error(err)
		}
	})
	return sim
}

func (s *pairedSim) ground(t *testing.T) *laptop.Client {
	t.Helper()
	client, err := laptop.New(s.endpoint, s.key[:], nil)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() {
		if err := client.Close(); err != nil && !errors.Is(err, net.ErrClosed) {
			t.Error(err)
		}
	})
	return client
}

func (s *pairedSim) awaitGround(t *testing.T, client *laptop.Client, condition string,
	ready func(protocol.Telemetry) bool) protocol.Telemetry {
	t.Helper()
	ctx, cancel := context.WithTimeout(s.ctx, 3*time.Second)
	defer cancel()
	var last *protocol.Telemetry
	for ctx.Err() == nil {
		if err := client.Poll(ctx); err != nil {
			t.Fatalf("ground poll while waiting for %s: %v", condition, err)
		}
		state := client.State()
		if !state.Connected || state.Telemetry == nil {
			t.Fatalf("missing authenticated telemetry while waiting for %s", condition)
		}
		last = state.Telemetry
		if esp := last.ESPStatus; esp != nil && (esp.Armed && !esp.PhysicalEnable) {
			t.Fatalf("paired controller violated a dry-run safety invariant: %+v", esp)
		}
		if ready(*last) {
			return *last
		}
		time.Sleep(15 * time.Millisecond)
	}
	if last == nil {
		t.Fatalf("no telemetry while waiting for %s", condition)
	}
	t.Fatalf("waiting for %s: telemetry=%+v ESP=%+v", condition, *last, last.ESPStatus)
	return protocol.Telemetry{}
}

func (s *pairedSim) sketchStatus(t *testing.T) ([FrameSize]byte, E3) {
	t.Helper()
	var wire [FrameSize]byte
	if err := s.bus.exchange([]byte{'s'}, wire[:]); err != nil {
		t.Fatal(err)
	}
	status, err := DecodeE3(wire[:])
	if err != nil {
		t.Fatal(err)
	}
	return wire, status
}

func (s *pairedSim) setEnable(t *testing.T, enabled bool) {
	t.Helper()
	level := byte('0')
	if enabled {
		level = '1'
	}
	var reply [1]byte
	if err := s.bus.exchange([]byte{'e', level}, reply[:]); err != nil || reply[0] != 'e' {
		t.Fatalf("simulated enable switch: %q (%v)", reply, err)
	}
}

func (s *pairedSim) sketchOutputs(t *testing.T) [4]uint16 {
	t.Helper()
	var wire [8]byte
	if err := s.bus.exchange([]byte{'o'}, wire[:]); err != nil {
		t.Fatal(err)
	}
	var outputs [4]uint16
	for i := range outputs {
		outputs[i] = binary.LittleEndian.Uint16(wire[2*i:])
	}
	return outputs
}

func (s *pairedSim) awaitSketch(t *testing.T, condition string, ready func(E3) bool) E3 {
	t.Helper()
	deadline := time.Now().Add(3 * time.Second)
	var status E3
	for time.Now().Before(deadline) {
		_, status = s.sketchStatus(t)
		if ready(status) {
			return status
		}
		time.Sleep(15 * time.Millisecond)
	}
	t.Fatalf("waiting for %s: sketch E3=%+v", condition, status)
	return E3{}
}

func (s *pairedSim) safety(t *testing.T, client *laptop.Client, action string) protocol.Receipt {
	t.Helper()
	ctx, err := laptop.WithControlGeneration(s.ctx, client.State().InputGeneration)
	if err != nil {
		t.Fatal(err)
	}
	receipt, err := client.Safety(ctx, action)
	if err != nil || receipt.Status != protocol.StatusQueued || !receipt.BenchOnly || receipt.Applied {
		t.Fatalf("%s receipt: %+v (%v)", action, receipt, err)
	}
	return receipt
}

func (s *pairedSim) manual(t *testing.T, client *laptop.Client, payload protocol.ManualPayload) {
	t.Helper()
	receipt, err := client.Manual(s.ctx, payload)
	if err != nil || receipt.Status != protocol.StatusQueued || !receipt.BenchOnly || receipt.Applied {
		t.Fatalf("manual receipt: %+v (%v)", receipt, err)
	}
}

func (s *pairedSim) mode(t *testing.T, client *laptop.Client, mode string) protocol.Receipt {
	t.Helper()
	control, err := laptop.WithControlGeneration(s.ctx, client.State().InputGeneration)
	if err != nil {
		t.Fatal(err)
	}
	ack, err := client.Mode(control, mode)
	if err != nil || ack.Status != protocol.StatusQueued || ack.Mode != mode || !ack.BenchOnly || ack.Applied {
		t.Fatalf("%s mode receipt: %+v (%v)", mode, ack, err)
	}
	return ack
}

func (s *pairedSim) armNeutral(t *testing.T, client *laptop.Client) {
	t.Helper()
	var refresh time.Time
	s.awaitGround(t, client, "armed after held neutral input", func(telem protocol.Telemetry) bool {
		if pairedManual(telem) && telem.ESPStatus.Armed && telem.ESPStatus.ManualFresh {
			return true
		}
		if now := time.Now(); !now.Before(refresh) {
			s.manual(t, client, protocol.ManualPayload{Hold: true, ArmHold: true})
			refresh = now.Add(75 * time.Millisecond)
		}
		return false
	})
	if outputs := s.sketchOutputs(t); outputs != [4]uint16{} {
		t.Fatalf("neutral arm produced a motor value: %v", outputs)
	}
}

func (s *pairedSim) armAndMove(t *testing.T, client *laptop.Client) protocol.Telemetry {
	t.Helper()
	s.setEnable(t, true)
	s.awaitGround(t, client, "enabled neutral MANUAL before arm hold", func(telem protocol.Telemetry) bool {
		return pairedManual(telem) && telem.ESPStatus.PhysicalEnable && !telem.ESPStatus.Armed &&
			!telem.ESPStatus.ManualFresh
	})
	s.armNeutral(t, client)
	s.manual(t, client, protocol.ManualPayload{Hold: true, Forward: .4})
	return s.awaitGround(t, client, "armed manual outputs before link loss", func(telem protocol.Telemetry) bool {
		return pairedManual(telem) && telem.Manual.Hold && telem.ESPStatus.Armed &&
			telem.ESPStatus.ManualFresh && s.sketchOutputs(t) == [4]uint16{0, 0, 400, 0}
	})
}

func pairedPaused(telemetry protocol.Telemetry) bool {
	esp := telemetry.ESPStatus
	return telemetry.ESPConnected && telemetry.BenchPaused && !telemetry.Manual.Hold &&
		esp != nil && esp.Mode == "pause" && esp.Owner == "none" && !esp.Armed && !esp.ManualFresh && !esp.Failsafe
}

func pairedManual(telemetry protocol.Telemetry) bool {
	esp := telemetry.ESPStatus
	return !telemetry.BenchPaused && esp != nil && esp.Mode == "manual" &&
		esp.Owner == "remote_manual" && !esp.Failsafe
}

func (s *pairedSim) connectPaused(t *testing.T) *laptop.Client {
	t.Helper()
	return s.connectPausedWithEnable(t, false)
}

func (s *pairedSim) connectPausedWithEnable(t *testing.T, enabled bool) *laptop.Client {
	t.Helper()
	client := s.ground(t)
	s.awaitGround(t, client, "PAUSE after session sync", func(telem protocol.Telemetry) bool {
		return pairedPaused(telem) && telem.ESPStatus.PhysicalEnable == enabled && telem.ESPStatus.AckMagic == "E1" &&
			telem.ESPStatus.LastE1Seq > 0 && telem.ESPStatus.AckSeq == telem.ESPStatus.LastE1Seq &&
			telem.ESPStatus.AckResult == "APPLIED" && telem.ESPStatus.E1AgeMS != nil
	})
	if !client.State().InputInhibited {
		t.Fatal("ground link re-enabled input without Resume")
	}
	return client
}

func TestPairedDiagnostics(t *testing.T) {
	t.Run("E5", func(t *testing.T) {
		s := startPairedSim(t, pairedFourFanExecutable(t), nil)
		client := s.connectPaused(t)
		var imu [7]byte
		imu[0] = 'i'
		for i, value := range [...]int16{1850, 150, -200} {
			binary.LittleEndian.PutUint16(imu[1+2*i:3+2*i], uint16(value))
		}
		var ack [1]byte
		if err := s.bus.exchange(imu[:], ack[:]); err != nil || ack[0] != 'i' {
			t.Fatalf("inject BNO055 sample: %v, ack %q", err, ack)
		}
		got := s.awaitGround(t, client, "E5 with fresh BNO055 motion", func(telem protocol.Telemetry) bool {
			return pairedPaused(telem) && telem.ESPStatus.Diag != nil && telem.ESPStatus.Diag.IMUFresh
		})
		st, d := got.ESPStatus, got.ESPStatus.Diag
		if !d.OK || d.Rev != 1 || d.Build != "dry_run" || d.Airframe != "4fan" || d.ESC != "3d" ||
			!d.Ready || d.HWFault || d.IMU != "ok" || d.GPR == nil || *d.GPR != [3]float64{18.5, 1.5, -2} ||
			d.Motors != [4]int16{} || d.AgeMS >= 500 || d.Errors != 0 || st.BusErrors != 0 {
			t.Fatalf("unexpected diagnostics %+v in status %+v", d, st)
		}
	})
	t.Run("old_firmware", func(t *testing.T) {
		s := startPairedSim(t, buildPairedSketch(t, "-DDTR_TEST_OLD_FIRMWARE=1"), nil)
		client := s.connectPaused(t)
		got := s.awaitGround(t, client, "old firmware marked after three missed E5 replies", func(telem protocol.Telemetry) bool {
			return pairedPaused(telem) && telem.ESPStatus.Diag != nil && !telem.ESPStatus.Diag.OK
		})
		diag := got.ESPStatus.Diag
		if *diag != (protocol.ESPDiag{Errors: 3}) || got.ESPStatus.BusErrors != 0 ||
			got.ESPStatus.AckResult != "APPLIED" || got.ESPStatus.AckSeq != got.ESPStatus.LastE1Seq {
			t.Fatalf("old firmware diagnostics disturbed control status: st=%+v diag=%+v", got.ESPStatus, diag)
		}
	})
}

func TestPairedPiXIAO(t *testing.T) {
	binary := pairedSketchExecutable(t)
	t.Run("reflected_safety_and_shadow_observation", func(t *testing.T) {
		const fixture = `{
			"source":"camera","ready":true,"frame_age_ms":12,
			"flight_telemetry":{
				"coordinates":{"target":{"label":"green_balloon"}},
				"outgoing":{
					"draft_packet":{"seq":101,"intent":"TRACK","fan_request":false,"target_vector":{"yaw_deg":3}},
					"legacy_jsonl":"{\"v\":1,\"seq\":101,\"cmd\":\"TRACK\",\"phase\":\"balloon\",\"fan\":false,\"target\":{\"label\":\"green_balloon\",\"yaw_deg\":3,\"age_ms\":15}}"
				}
			}
		}`
		source := newPairedSource(t, fixture)
		s := startPairedSim(t, binary, source)
		client := s.connectPaused(t)
		s.safety(t, client, "resume")
		s.awaitGround(t, client, "neutral MANUAL", func(telem protocol.Telemetry) bool {
			return pairedManual(telem) && !telem.Manual.Hold && !telem.ESPStatus.ManualFresh
		})
		s.manual(t, client, protocol.ManualPayload{Hold: true})
		s.awaitGround(t, client, "controller receives neutral manual hold", func(telem protocol.Telemetry) bool {
			return pairedManual(telem) && telem.Manual.Hold && telem.Manual.Axes != nil &&
				*telem.Manual.Axes == [4]float64{} && telem.ESPStatus.ManualFresh &&
				telem.ESPStatus.AckResult == "RECEIVED"
		})
		s.awaitGround(t, client, "manual lease expiry", func(telem protocol.Telemetry) bool {
			return pairedManual(telem) && !telem.Manual.Hold && !telem.ESPStatus.ManualFresh &&
				telem.Manual.Reason == "manual_expired"
		})

		source.Fetch(s.ctx)
		s.awaitGround(t, client, "shadow E2 acknowledgement and source observation", func(telem protocol.Telemetry) bool {
			v := telem.Vision
			return pairedManual(telem) && v.Source == "camera" && v.Ready && v.FrameSequence != nil &&
				*v.FrameSequence == 101 && v.Target != nil && v.Target.YawDeg != nil && *v.Target.YawDeg == 3 &&
				telem.ESPStatus.VisionFresh && telem.ESPStatus.AckMagic == "E2" &&
				telem.ESPStatus.AckResult == "SHADOW_LOGGED" && telem.ESPStatus.LastE2Seq > 0 &&
				telem.ESPStatus.AckSeq == telem.ESPStatus.LastE2Seq && telem.ESPStatus.E2AgeMS != nil
		})
		s.safety(t, client, "pause")
		s.awaitGround(t, client, "operator PAUSE", pairedPaused)
		s.safety(t, client, "resume")
		s.awaitGround(t, client, "MANUAL after PAUSE", pairedManual)
		s.safety(t, client, "estop")
		s.awaitGround(t, client, "controller E-stop latch", func(telem protocol.Telemetry) bool {
			return telem.BenchEstop && telem.BenchPaused && !telem.Manual.Hold && telem.ESPStatus != nil &&
				telem.ESPStatus.Mode == "estop" && telem.ESPStatus.EstopLatched
		})
		s.safety(t, client, "reset")
		s.awaitGround(t, client, "reset clears E-stop and retains PAUSE", func(telem protocol.Telemetry) bool {
			return pairedPaused(telem) && !telem.BenchEstop && !telem.ESPStatus.EstopLatched
		})
		s.safety(t, client, "resume")
		s.awaitGround(t, client, "fresh MANUAL after reset", func(telem protocol.Telemetry) bool {
			return pairedManual(telem) && !telem.Manual.Hold && !telem.ESPStatus.ManualFresh
		})
	})

	t.Run("dry_run_enable_manual_cutoff_rearm_and_neutral_auto", func(t *testing.T) {
		const lost = `{
			"source":"camera","ready":true,"frame_age_ms":12,
			"flight_telemetry":{"outgoing":{
				"draft_packet":{"seq":102,"intent":"LOST","fan_request":false},
				"legacy_jsonl":"{\"v\":1,\"seq\":102,\"cmd\":\"LOST\",\"phase\":\"goal\",\"fan\":false,\"lost_ms\":10,\"target\":null}"
			}}
		}`
		source := newPairedSource(t, lost)
		s := startPairedSim(t, binary, source)
		client := s.connectPaused(t)
		s.safety(t, client, "resume")
		s.setEnable(t, true)
		s.awaitGround(t, client, "enabled MANUAL before neutral arm", func(telem protocol.Telemetry) bool {
			return pairedManual(telem) && telem.ESPStatus.PhysicalEnable && !telem.ESPStatus.Armed
		})
		s.armNeutral(t, client)
		release := func() {
			s.manual(t, client, protocol.ManualPayload{})
			s.awaitGround(t, client, "release returns all dry-run outputs to neutral", func(telem protocol.Telemetry) bool {
				return pairedManual(telem) && !telem.Manual.Hold && telem.ESPStatus.Armed &&
					!telem.ESPStatus.ManualFresh && s.sketchOutputs(t) == [4]uint16{}
			})
		}
		release()

		auto := s.mode(t, client, "auto")
		s.awaitGround(t, client, "controller declines AUTO without fresh vision", func(telem protocol.Telemetry) bool {
			esp := telem.ESPStatus
			return pairedManual(telem) && telem.Mode == "auto" && !telem.AutoActive &&
				telem.ControlEpoch == auto.Epoch && esp.Armed && !esp.VisionFresh && esp.LastE2Seq == 0 &&
				esp.AckMagic == "E1" && esp.AckResult == "REJECTED" && esp.RejectReason == "CONTROLLER_GATE"
		})
		s.mode(t, client, "manual")
		s.awaitGround(t, client, "explicit MANUAL request", func(telem protocol.Telemetry) bool {
			return pairedManual(telem) && telem.Mode == "manual" && telem.ESPStatus.Armed
		})

		move := protocol.ManualPayload{Hold: true, Up: .4, Right: .15}
		want := [4]uint16{550, 250, 0, 0}
		awaitManualOutput := func() protocol.Telemetry {
			return s.awaitGround(t, client, "manual mix in dry-run HAL and applied E1 reflected over UDP", func(telem protocol.Telemetry) bool {
				return pairedManual(telem) && telem.Manual.Hold && telem.ESPStatus.Armed &&
					telem.ESPStatus.ManualFresh && telem.ESPStatus.AckMagic == "E1" &&
					telem.ESPStatus.AckResult == "APPLIED" && s.sketchOutputs(t) == want
			})
		}
		s.manual(t, client, move)
		awaitManualOutput()
		release()

		s.manual(t, client, move)
		awaitManualOutput()
		s.setEnable(t, false)
		_, cut := s.sketchStatus(t)
		if outputs := s.sketchOutputs(t); outputs != [4]uint16{} || cut.Flags&(E3Armed|E3PhysicalEnable) != 0 {
			t.Fatalf("enable cutoff: outputs=%v E3=%+v", outputs, cut)
		}
		s.awaitGround(t, client, "open enable reflected by E3", func(telem protocol.Telemetry) bool {
			return pairedManual(telem) && !telem.ESPStatus.Armed && !telem.ESPStatus.PhysicalEnable
		})
		s.manual(t, client, protocol.ManualPayload{})
		s.setEnable(t, true)
		s.awaitGround(t, client, "enable restored with no automatic re-arm", func(telem protocol.Telemetry) bool {
			return pairedManual(telem) && telem.ESPStatus.PhysicalEnable && !telem.ESPStatus.Armed &&
				!telem.Manual.Hold && !telem.ESPStatus.ManualFresh
		})
		s.armNeutral(t, client)
		release()

		source.Fetch(s.ctx)
		auto = s.mode(t, client, "auto")
		neutralAuto := func(telem protocol.Telemetry) bool {
			esp := telem.ESPStatus
			return telem.AutoActive && telem.Mode == "auto" && telem.ControlEpoch == auto.Epoch &&
				esp != nil && esp.Mode == "auto" && esp.Owner == "vision" && esp.Armed &&
				s.sketchOutputs(t) == [4]uint16{}
		}
		s.awaitGround(t, client, "fresh goal-phase LOST acknowledgement confirms neutral AUTO", func(telem protocol.Telemetry) bool {
			esp, vision := telem.ESPStatus, telem.Vision
			return neutralAuto(telem) && vision.Ready && vision.FrameSequence != nil && *vision.FrameSequence == 102 &&
				vision.Intent != nil && *vision.Intent == "LOST" && vision.Target == nil &&
				esp.VisionFresh && esp.AckMagic == "E2" && esp.AckResult == "APPLIED" &&
				esp.LastE2Seq != 0 && esp.AckSeq == esp.LastE2Seq
		})
		s.awaitGround(t, client, "stale vision in AUTO keeps outputs neutral", func(telem protocol.Telemetry) bool {
			return neutralAuto(telem) && !telem.ESPStatus.VisionFresh && telem.ESPStatus.E2AgeMS != nil &&
				*telem.ESPStatus.E2AgeMS >= 400 && telem.ESPStatus.AckMagic == "E1"
		})
		s.manual(t, client, move)
		takeover := awaitManualOutput()
		if takeover.AutoActive || takeover.Mode != "manual" || takeover.ControlEpoch != auto.Epoch+1 {
			t.Fatalf("manual input did not take over AUTO: %+v", takeover)
		}
		release()
		s.setEnable(t, false)
	})

	t.Run("ground_session_loss", func(t *testing.T) {
		s := startPairedSim(t, binary, nil)
		client := s.connectPaused(t)
		s.safety(t, client, "resume")
		initial := s.armAndMove(t, client)
		if err := client.Close(); err != nil {
			t.Fatal(err)
		}
		s.awaitSketch(t, "PAUSE with Pi-to-controller link still active and zero outputs", func(st E3) bool {
			return st.Mode == ESPPause && st.Flags&(E3Armed|E3ManualFresh|E3Failsafe) == 0 &&
				st.LastE1Seq > initial.ESPStatus.LastE1Seq && st.E1AgeMS < 200 && s.sketchOutputs(t) == [4]uint16{}
		})
		client = s.connectPausedWithEnable(t, true)
		s.safety(t, client, "resume")
		s.awaitGround(t, client, "fresh MANUAL after reconnect", pairedManual)
	})

	t.Run("controller_link_loss", func(t *testing.T) {
		s := startPairedSim(t, binary, nil)
		client := s.connectPaused(t)
		s.safety(t, client, "resume")
		manual := s.armAndMove(t, client)
		s.bus.fault.Store(uint32(pairedBusOffline))
		s.awaitGround(t, client, "ground telemetry reports controller disconnected", func(telem protocol.Telemetry) bool {
			return !telem.ESPConnected && telem.ESPStatus == nil && telem.BenchOnly &&
				strings.HasPrefix(telem.ControllerStatus, "disconnected; last_error=E1 write; bus_errors=") &&
				telem.ControlEpoch == manual.ControlEpoch
		})
		s.awaitSketch(t, "sketch E1 silence failsafe with zero outputs", func(st E3) bool {
			return st.Mode == ESPFailsafe && st.Flags&E3Failsafe != 0 && st.Flags&(E3Armed|E3ManualFresh) == 0 &&
				st.E1AgeMS >= 250 && s.sketchOutputs(t) == [4]uint16{}
		})
		s.bus.fault.Store(uint32(pairedBusOK))
		s.awaitGround(t, client, "resync requires a new Resume", pairedPaused)
		if !client.State().InputInhibited {
			t.Fatal("resync cleared the ground pause")
		}
		s.safety(t, client, "resume")
		s.awaitGround(t, client, "MANUAL after explicit Resume", pairedManual)
	})

	for _, tc := range []struct {
		name  string
		fault pairedBusFault
	}{
		{"bad_crc_response", pairedBusBadCRC},
		{"stale_response", pairedBusOldAck},
	} {
		t.Run(tc.name, func(t *testing.T) {
			s := startPairedSim(t, binary, nil)
			client := s.connectPaused(t)
			old, paused := s.sketchStatus(t)
			s.bus.oldAck.Store(&old)
			s.safety(t, client, "resume")
			s.awaitGround(t, client, "MANUAL before acknowledgement fault", pairedManual)
			s.bus.fault.Store(uint32(tc.fault))
			s.awaitGround(t, client, "invalid acknowledgements expire reflected status", func(telem protocol.Telemetry) bool {
				return !telem.ESPConnected && telem.ESPStatus == nil &&
					strings.HasPrefix(telem.ControllerStatus, "disconnected; last_error=E3 read after E1; bus_errors=")
			})
			_, current := s.sketchStatus(t)
			if current.Session != paused.Session || current.LastE1Seq <= paused.LastE1Seq ||
				current.AckResult != AckApplied || current.AckSeq != current.LastE1Seq {
				t.Fatalf("sketch did not receive valid E1 during response fault: %+v", current)
			}
			s.bus.fault.Store(uint32(pairedBusOK))
			s.awaitGround(t, client, "valid acknowledgement after fault", func(telem protocol.Telemetry) bool {
				return pairedPaused(telem) && telem.ESPStatus.BusErrors > 0 &&
					telem.ESPStatus.LastError == "E3 read after E1"
			})
		})
	}
}

func TestPairedPiXIAO4Fan(t *testing.T) {
	binary := pairedFourFanExecutable(t)
	s := startPairedSim(t, binary, nil)
	client := s.connectPaused(t)
	s.safety(t, client, "resume")
	s.setEnable(t, true)
	s.awaitGround(t, client, "enabled MANUAL before arm", func(telem protocol.Telemetry) bool {
		return pairedManual(telem) && telem.ESPStatus.PhysicalEnable && !telem.ESPStatus.Armed
	})
	s.armNeutral(t, client)

	// Test 4-fan signed lift (descent) + reverse yaw on tail fan.
	s.manual(t, client, protocol.ManualPayload{Hold: true, Up: -0.4, Yaw: -0.3})
	s.awaitGround(t, client, "4-fan bidirectional lift and tail yaw", func(telem protocol.Telemetry) bool {
		out := s.signedOutputs(t)
		return pairedManual(telem) && telem.ESPStatus.Armed && out[0] < -300 && out[1] < -300 && out[2] == 0 && out[3] == 0
	})

	// Test manual front capture fan suction + aerodynamic coupling onto mid-aft forward fan.
	s.manual(t, client, protocol.ManualPayload{Hold: true, Fan: "suction"})
	s.awaitGround(t, client, "manual capture fan suction and forward coupling", func(telem protocol.Telemetry) bool {
		out := s.signedOutputs(t)
		return pairedManual(telem) && telem.ESPStatus.FanActive && out[3] > 350 && out[2] > 0
	})

	// Test manual front capture fan reverse blow for scoring.
	s.manual(t, client, protocol.ManualPayload{Hold: true, Fan: "blow"})
	s.awaitGround(t, client, "manual capture fan reverse blow", func(telem protocol.Telemetry) bool {
		out := s.signedOutputs(t)
		return pairedManual(telem) && telem.ESPStatus.FanActive && out[3] < -350
	})

	// Instant D9 cutoff drops all four fans to zero.
	s.setEnable(t, false)
	if out := s.signedOutputs(t); out != [4]int16{} {
		t.Fatalf("D9 cutoff left non-zero 4-fan outputs: %v", out)
	}
}

func TestPairedPiXIAO4Fan1D(t *testing.T) {
	s := startPairedSim(t, buildPairedFourFan1D(t), nil)
	s.assertFourFanProfile(t, true)
	client := s.connectPaused(t)
	s.safety(t, client, "resume")
	s.setEnable(t, true)
	s.awaitGround(t, client, "enabled MANUAL before arm", func(telem protocol.Telemetry) bool {
		return pairedManual(telem) && telem.ESPStatus.PhysicalEnable && !telem.ESPStatus.Armed
	})
	s.armNeutral(t, client)

	apply := func(phase string, cmd protocol.ManualPayload, fanActive bool, check func([4]int16) bool) {
		_, prior := s.sketchStatus(t)
		axes := [4]float64{cmd.Forward, cmd.Right, cmd.Up, cmd.Yaw}
		var refresh time.Time
		s.awaitGround(t, client, phase, func(telem protocol.Telemetry) bool {
			esp := telem.ESPStatus
			if pairedManual(telem) && esp.Armed && esp.ManualFresh && esp.FanActive == fanActive &&
				esp.AckMagic == "E1" && esp.AckResult == "APPLIED" && esp.AckSeq == esp.LastE1Seq &&
				esp.LastE1Seq != prior.LastE1Seq && telem.Manual.Hold &&
				telem.Manual.Axes != nil && *telem.Manual.Axes == axes && check(s.signedOutputs(t)) {
				return true
			}
			if now := time.Now(); !now.Before(refresh) {
				s.manual(t, client, cmd)
				refresh = now.Add(75 * time.Millisecond)
			}
			return false
		})
	}

	var zero [4]int16
	apply("positive lift, yaw and forward thrust",
		protocol.ManualPayload{Hold: true, Up: .4, Yaw: .3, Forward: .3}, false,
		func(out [4]int16) bool { return out[0] > 300 && out[1] > 250 && out[2] > 250 && out[3] == 0 })
	apply("negative lift, yaw and forward thrust clamped",
		protocol.ManualPayload{Hold: true, Up: -.4, Yaw: -.3, Forward: -.3}, false,
		func(out [4]int16) bool { return out == zero })
	suction := protocol.ManualPayload{Hold: true, Fan: "suction"}
	suctionOutputs := func(out [4]int16) bool {
		return out[0] == 0 && out[1] == 0 && out[2] > 0 && out[3] > 350
	}
	apply("manual suction and forward coupling", suction, true, suctionOutputs)
	apply("manual reverse blow and reverse coupling clamped",
		protocol.ManualPayload{Hold: true, Fan: "blow"}, false,
		func(out [4]int16) bool { return out == zero })

	apply("manual suction restored before D9 cutoff", suction, true, suctionOutputs)
	s.setEnable(t, false)
	if out := s.signedOutputs(t); out != zero {
		t.Fatalf("D9 cutoff left non-zero four-fan 1D outputs: %v", out)
	}
	s.awaitGround(t, client, "D9 open, disarmed with zero outputs", func(telem protocol.Telemetry) bool {
		esp := telem.ESPStatus
		return esp != nil && !esp.PhysicalEnable && !esp.Armed && s.signedOutputs(t) == zero
	})
}
