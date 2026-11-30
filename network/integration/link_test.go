package integration_test

import (
	"context"
	"encoding/json"
	"net"
	"net/http"
	"net/http/httptest"
	"strings"
	"sync/atomic"
	"testing"
	"time"

	"dtr.local/link/laptop"
	"dtr.local/link/pibridge"
	"dtr.local/link/protocol"
)

// Use the actual HTTP normalizer, Pi receiver, codec and laptop client together.
// Preview identity deliberately differs from the current telemetry identity.
func TestTelemetryIdentityAndSelectedVectorAcrossPeers(t *testing.T) {
	for _, tc := range []struct {
		name, intent, slot string
		missingSequence    bool
	}{
		{"track", "TRACK", "target", false},
		{"avoid", "AVOID", "avoid", false},
		{"missing_identity", "TRACK", "target", true},
	} {
		t.Run(tc.name, func(t *testing.T) {
			draft := map[string]any{"intent": tc.intent, "target_vector": map[string]any{"yaw_deg": 11, "elev_m": 2, "travel_m": 3}}
			if !tc.missingSequence {
				draft["seq"] = 99
			}
			body, err := json.Marshal(map[string]any{
				"source": "camera", "ready": true, "frame_age_ms": 10,
				"frame": map[string]any{"sequence": 8},
				"flight_telemetry": map[string]any{
					"coordinates": map[string]any{tc.slot: map[string]any{"label": "red", "box_px": []float64{1, 2, 3, 4}, "body_xyz_m": []float64{3, 1, 2}}},
					"outgoing":    map[string]any{"draft_packet": draft},
				},
			})
			if err != nil {
				t.Fatal(err)
			}
			httpSource := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) { _, _ = w.Write(body) }))
			defer httpSource.Close()
			source, err := pibridge.NewSource(httpSource.URL)
			if err != nil {
				t.Fatal(err)
			}
			source.Fetch(context.Background())
			conn, err := pibridge.Listen("127.0.0.1", 0)
			if err != nil {
				t.Fatal(err)
			}
			journal, err := pibridge.NewJournal(t.TempDir() + "/pi.jsonl")
			if err != nil {
				conn.Close()
				t.Fatal(err)
			}
			ctx, cancel := context.WithCancel(context.Background())
			done := make(chan error, 1)
			key := make([]byte, 32) // Synthetic test key, never a bench credential.
			go func() { done <- pibridge.NewServer(journal, source).Serve(ctx, conn, key) }()
			defer func() {
				cancel()
				if err := <-done; err != nil {
					t.Error(err)
				}
				conn.Close()
				if err := journal.Close(); err != nil {
					t.Error(err)
				}
			}()
			client, err := laptop.New(conn.LocalAddr().String(), key, nil)
			if err != nil {
				t.Fatal(err)
			}
			defer client.Close()
			if err := client.Poll(context.Background()); err != nil {
				t.Fatal(err)
			}
			state := client.State()
			if !state.Connected || state.Telemetry == nil || !state.Telemetry.Vision.Ready {
				t.Fatal("missing live telemetry", state)
			}
			v := state.Telemetry.Vision
			if tc.missingSequence {
				if v.FrameSequence != nil {
					t.Fatal("preview identity used for current geometry", *v.FrameSequence)
				}
			} else if v.FrameSequence == nil || *v.FrameSequence != 99 {
				t.Fatal("telemetry identity mismatch", v.FrameSequence)
			}
			selected := v.Target
			if tc.slot == "avoid" {
				selected = v.Avoid
				if v.Target != nil {
					t.Fatal("avoid observation became a target")
				}
			}
			if selected == nil || selected.YawDeg == nil || *selected.YawDeg != 11 || selected.ElevM == nil || *selected.ElevM != 2 || selected.TravelM == nil || *selected.TravelM != 3 {
				t.Fatalf("selected vector lost: %+v", selected)
			}
		})
	}
}

func TestBenchSafetyAcrossAuthenticatedPeers(t *testing.T) {
	conn, err := pibridge.Listen("127.0.0.1", 0)
	if err != nil {
		t.Fatal(err)
	}
	journal, err := pibridge.NewJournal(t.TempDir() + "/bench.jsonl")
	if err != nil {
		t.Fatal(err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan error, 1)
	key := make([]byte, 32)
	go func() { done <- pibridge.NewServer(journal, nil).Serve(ctx, conn, key) }()
	defer func() {
		cancel()
		if e := <-done; e != nil {
			t.Error(e)
		}
		conn.Close()
		if e := journal.Close(); e != nil {
			t.Error(e)
		}
	}()
	client, err := laptop.New(conn.LocalAddr().String(), key, nil)
	if err != nil {
		t.Fatal(err)
	}
	defer client.Close()
	if err = client.Poll(ctx); err != nil {
		t.Fatal(err)
	}
	startup, err := laptop.WithControlGeneration(ctx, client.State().InputGeneration)
	if err != nil {
		t.Fatal(err)
	}
	if receipt, err := client.Safety(startup, "resume"); err != nil || receipt.Status != protocol.StatusQueued {
		t.Fatal("startup resume", receipt, err)
	}
	if _, err = client.Manual(ctx, protocol.ManualPayload{Hold: true, Forward: .5}); err != nil {
		t.Fatal(err)
	}
	receipt, err := client.Safety(ctx, "stop")
	if err != nil || receipt.Status != protocol.StatusQueued || receipt.Applied {
		t.Fatal("stop", receipt, err)
	}
	receipt, err = client.Safety(ctx, "estop")
	if err != nil || !receipt.BenchEstop || receipt.Status != protocol.StatusQueued {
		t.Fatal("estop", receipt, err)
	}
	if _, err = client.Mission(ctx, protocol.MissionPayload{Op: 1}); err == nil {
		t.Fatal("latched mission accepted")
	}
	if err = client.Poll(ctx); err != nil {
		t.Fatal(err)
	}
	state := client.State()
	if !state.InputInhibited || state.EstopStatus != "confirmed" || state.Telemetry == nil || !state.Telemetry.BenchEstop || state.Telemetry.Manual.Hold {
		t.Fatal("unconfirmed bench latch", state)
	}
	client.Reset()
	if !client.State().InputInhibited {
		t.Fatal("mission reset cleared latch")
	}
	resetCtx, err := laptop.WithControlGeneration(ctx, client.State().InputGeneration)
	if err != nil {
		t.Fatal(err)
	}
	receipt, err = client.Safety(resetCtx, "reset")
	if err != nil || receipt.BenchEstop || receipt.Status != protocol.StatusQueued {
		t.Fatal("reset", receipt, err)
	}
	if err = client.Poll(ctx); err != nil {
		t.Fatal(err)
	}
	state = client.State()
	if !state.InputInhibited || !state.PauseRequested || state.Telemetry.Manual.Hold {
		t.Fatal("E-stop reset cleared pause", state)
	}
	resumeCtx, err := laptop.WithControlGeneration(ctx, client.State().InputGeneration)
	if err != nil {
		t.Fatal(err)
	}
	receipt, err = client.Safety(resumeCtx, "resume")
	if err != nil || receipt.BenchPaused || client.State().InputInhibited {
		t.Fatal("explicit resume", receipt, err, client.State())
	}
	if err = client.Poll(ctx); err != nil {
		t.Fatal(err)
	}
	if client.State().Telemetry.Manual.Hold {
		t.Fatal("resume replayed held input")
	}

}

func TestWaitingConsoleAuthenticatesWithoutAutomaticallyResuming(t *testing.T) {
	interfaces, err := net.Interfaces()
	if err != nil {
		t.Fatal(err)
	}
	name := ""
	for _, iface := range interfaces {
		addresses, _ := iface.Addrs()
		for _, a := range addresses {
			if subnet, ok := a.(*net.IPNet); ok && subnet.IP.Equal(net.ParseIP("127.0.0.1")) {
				name = iface.Name
			}
		}
	}
	if name == "" {
		t.Skip("no loopback")
	}
	conn, err := pibridge.Listen("127.0.0.1", 0)
	if err != nil {
		t.Fatal(err)
	}
	defer conn.Close()
	journal, err := pibridge.NewJournal(t.TempDir() + "/pi.jsonl")
	if err != nil {
		t.Fatal(err)
	}
	defer journal.Close()
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	done := make(chan error, 1)
	key := make([]byte, 32)
	go func() { done <- pibridge.NewServer(journal, nil).Serve(ctx, conn, key) }()
	defer func() {
		cancel()
		if err := <-done; err != nil {
			t.Error(err)
		}
	}()
	client, err := laptop.NewWaitingOnInterface(conn.LocalAddr().String(), name, key, nil)
	if err != nil {
		t.Fatal(err)
	}
	defer client.Close()
	if err = client.Poll(ctx); err != nil {
		t.Fatal(err)
	}
	state := client.State()
	if !state.Connected || !state.PauseRequested || !state.InputInhibited {
		t.Fatal("connection resumed controls", state)
	}
	fresh, err := laptop.WithControlGeneration(ctx, state.InputGeneration)
	if err != nil {
		t.Fatal(err)
	}
	receipt, err := client.Safety(fresh, "resume")
	if err != nil || receipt.Status != protocol.StatusQueued || client.State().PauseRequested {
		t.Fatal("fresh Resume failed", receipt, err)
	}
}

func TestV5OperatorHTTPModeTakeoverAndDisarm(t *testing.T) {
	conn, err := pibridge.Listen("127.0.0.1", 0)
	if err != nil {
		t.Fatal(err)
	}
	defer conn.Close()
	journal, err := pibridge.NewJournal(t.TempDir() + "/v5.jsonl")
	if err != nil {
		t.Fatal(err)
	}
	defer journal.Close()
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan error, 1)
	key := make([]byte, 32)
	go func() { done <- pibridge.NewServer(journal, nil).Serve(ctx, conn, key) }()
	defer func() {
		cancel()
		if err := <-done; err != nil {
			t.Error(err)
		}
	}()
	client, err := laptop.New(conn.LocalAddr().String(), key, nil)
	if err != nil {
		t.Fatal(err)
	}
	defer client.Close()
	const host = "127.0.0.1:8782"
	handler := laptop.Handler(client, host)
	poll := func() laptop.State {
		t.Helper()
		if err := client.Poll(ctx); err != nil {
			t.Fatal(err)
		}
		r := httptest.NewRequest(http.MethodGet, "http://"+host+"/api/state", nil)
		out := httptest.NewRecorder()
		handler.ServeHTTP(out, r)
		var s laptop.State
		if err := json.Unmarshal(out.Body.Bytes(), &s); err != nil || out.Code != 200 || s.Telemetry == nil {
			t.Fatalf("state: %d %s (%v)", out.Code, out.Body, err)
		}
		return s
	}
	post := func(path, body, generation string, status int) protocol.Receipt {
		t.Helper()
		r := httptest.NewRequest(http.MethodPost, "http://"+host+path, strings.NewReader(body))
		r.Header.Set("X-DTR-Request", "1")
		r.Header.Set("Content-Type", "application/json")
		if generation != "" {
			r.Header.Set("X-DTR-Control-Generation", generation)
		}
		w := httptest.NewRecorder()
		handler.ServeHTTP(w, r)
		if w.Code != status {
			t.Fatalf("%s %s: %d %s", path, body, w.Code, w.Body)
		}
		var response struct {
			Receipt          protocol.Receipt
			ESPStatus        *protocol.ESPStatus `json:"esp_status"`
			ControllerActual *string             `json:"controller_actual"`
		}
		if status == 200 && (json.Unmarshal(w.Body.Bytes(), &response) != nil ||
			response.Receipt.Status != protocol.StatusQueued || response.Receipt.Applied ||
			response.ESPStatus != nil || response.ControllerActual != nil) {
			t.Fatalf("invalid response: %s", w.Body)
		}
		return response.Receipt
	}

	s := poll()
	if !s.PauseRequested || !s.BenchOnly || s.ESPConnected || s.ESPStatus != nil ||
		s.Telemetry.ControlEpoch != 1 || s.ModeRequested != "manual" || s.ModeStatus != "clear" {
		t.Fatalf("startup state: %+v", s)
	}
	post("/api/mode", `{"mode":"auto"}`, "", 400)
	post("/api/mode", `{"mode":"auto"}`, s.InputGeneration, 409)
	post("/api/resume", `{}`, s.InputGeneration, 200)
	s = poll()
	previousGeneration := s.InputGeneration
	time.Sleep(time.Duration(protocol.FreshMS+20) * time.Millisecond)
	auto := post("/api/mode", `{"mode":"auto"}`, previousGeneration, 200)
	s = poll()
	if auto.Mode != "auto" || s.ModeRequested != "auto" || s.ModeStatus != "confirmed" ||
		!s.Telemetry.AutoActive || s.Telemetry.ControlEpoch != auto.Epoch {
		t.Fatal("AUTO not confirmed by Pi consent", auto, s)
	}

	manual := post("/api/manual", `{"forward":0.2,"right":0,"up":0,"yaw":0,"hold":true}`, s.InputGeneration, 200)
	s = poll()
	if manual.Mode != "manual" || manual.Epoch != auto.Epoch+1 || s.Telemetry.AutoActive || !s.Telemetry.Manual.Hold {
		t.Fatal("held input did not take over", manual, s)
	}
	takeover := post("/api/mode", `{"mode":"manual"}`, "", 200)
	s = poll()
	if s.InputGeneration == previousGeneration || s.Telemetry.Manual.Hold || takeover.Epoch != manual.Epoch+1 || s.PauseRequested {
		t.Fatal("manual mode did not clear held axes", takeover, s)
	}
	post("/api/mode", `{"mode":"auto"}`, previousGeneration, 409)
	auto = post("/api/mode", `{"mode":"auto"}`, s.InputGeneration, 200)
	s = poll()
	takeover = post("/api/mode", `{"mode":"manual"}`, "", 200)
	s = poll()
	if s.ModeRequested != "manual" || s.ModeStatus != "confirmed" || s.PauseRequested || s.Telemetry.AutoActive ||
		takeover.Mode != "manual" || takeover.Epoch != auto.Epoch+1 {
		t.Fatal("explicit takeover did not switch AUTO directly to MANUAL", takeover, s)
	}

	post("/api/manual", `{"forward":0,"right":0,"up":0,"yaw":0,"hold":true,"arm_hold":true}`, s.InputGeneration, 200)
	post("/api/disarm", `{"extra":true}`, "", 400)
	disarm := post("/api/disarm", `{}`, "", 200)
	s = poll()
	if !disarm.BenchPaused || s.Telemetry.AutoActive || s.Telemetry.Manual.Hold || !s.InputInhibited {
		t.Fatal("disarm did not inhibit input", disarm, s)
	}
}

func TestDroppedPollRetainsOwnerAndDoesNotDelayEstop(t *testing.T) {
	conn, err := pibridge.Listen("127.0.0.1", 0)
	if err != nil {
		t.Fatal(err)
	}
	journal, err := pibridge.NewJournal(t.TempDir() + "/pi.jsonl")
	if err != nil {
		conn.Close()
		t.Fatal(err)
	}
	defer journal.Close()
	var dropNextPoll atomic.Bool
	dropped := make(chan struct{}, 1)
	requests := make(chan protocol.Packet, 16)
	key := make([]byte, 32)
	exited := make(chan struct{})
	go func() {
		defer close(exited)
		server := pibridge.NewUnpausedBenchServer(journal, nil)
		start := time.Now()
		var buf [protocol.MaxDatagram + 1]byte
		for {
			n, peer, err := conn.ReadFromUDPAddrPort(buf[:])
			if err != nil {
				return
			}
			req, err := protocol.Unmarshal(key, buf[:n])
			if err != nil {
				continue
			}
			requests <- req
			out := server.Handle(req, peer, uint64(time.Since(start).Milliseconds()))
			if out == nil {
				continue
			}
			if req.Kind == protocol.Poll && dropNextPoll.Swap(false) {
				dropped <- struct{}{}
				continue
			}
			if wire, err := protocol.Marshal(key, *out); err == nil {
				conn.WriteToUDPAddrPort(wire, peer)
			}
		}
	}()
	defer func() {
		conn.Close()
		<-exited
	}()
	client, err := laptop.New(conn.LocalAddr().String(), key, nil)
	if err != nil {
		t.Fatal(err)
	}
	defer client.Close()
	ctx, cancel := context.WithTimeout(context.Background(), 2*time.Second)
	defer cancel()
	if err := client.Poll(ctx); err != nil {
		t.Fatal(err)
	}
	hello, initial := <-requests, <-requests
	if hello.Kind != protocol.Hello || initial.Kind != protocol.Poll {
		t.Fatal("unexpected handshake")
	}

	time.Sleep(120 * time.Millisecond)
	dropNextPoll.Store(true)
	if err := client.Poll(ctx); err == nil {
		t.Fatal("dropped reply was reported as received")
	}
	select {
	case <-dropped:
	default:
		t.Fatal("Pi did not accept the dropped poll")
	}
	if state := client.State(); !state.Connected || state.PauseRequested {
		t.Fatal("one dropped reply invalidated the session", state)
	}
	if err := client.Poll(ctx); err != nil {
		t.Fatal("original session stopped accepting polls", err)
	}
	if state := client.State(); state.Telemetry == nil || state.Telemetry.BenchPaused {
		t.Fatal("Pi paused after a single dropped reply", state)
	}

	time.Sleep(time.Duration(protocol.FreshMS+20) * time.Millisecond)
	dropNextPoll.Store(true)
	poll := make(chan error, 1)
	go func() { poll <- client.Poll(ctx) }()
	select {
	case <-dropped:
	case <-ctx.Done():
		t.Fatal("Pi did not accept the poll that E-stop should interrupt")
	}
	urgent, cancelUrgent := context.WithTimeout(ctx, 150*time.Millisecond)
	defer cancelUrgent()
	ack, err := client.Safety(urgent, "estop")
	if err != nil || !ack.BenchEstop || !ack.BenchPaused {
		t.Fatal("E-stop did not reach the Pi within 150 ms", ack, err)
	}
	if err := <-poll; err == nil {
		t.Fatal("interrupted poll unexpectedly succeeded")
	}
	for _, kind := range []protocol.Kind{protocol.Poll, protocol.Poll, protocol.Poll, protocol.Safety} {
		select {
		case req := <-requests:
			if req.Kind != kind || req.Session != initial.Session {
				t.Fatalf("unexpected request kind or session, got %v %x, want %v %x", req.Kind, req.Session, kind, initial.Session)
			}
		case <-ctx.Done():
			t.Fatal("missing request", kind)
		}
	}
}
