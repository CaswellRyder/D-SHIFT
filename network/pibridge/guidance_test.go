package pibridge

import (
	"encoding/json"
	"testing"
	"time"

	"dtr.local/link/protocol"
)

func guidanceFixture(t *testing.T, cmd, phase, source string, target map[string]any, fan bool) []byte {
	t.Helper()
	var lostMS any
	if cmd == "LOST" {
		lostMS = 299
	}
	message := map[string]any{
		"v": 1, "seq": 101, "t_ms": 123456, "cmd": cmd, "phase": phase, "goal_color": "orange",
		"fan": fan, "lost_ms": lostMS, "search_dir": -1, "target": target,
	}
	line, err := json.Marshal(message)
	if err != nil {
		t.Fatal(err)
	}
	raw, err := json.Marshal(map[string]any{
		"source": source, "ready": true, "frame_age_ms": 10.5, "phase": "search",
		"flight_telemetry": map[string]any{"outgoing": map[string]any{
			"legacy_jsonl": string(line) + "\n",
			"draft_packet": map[string]any{"seq": 101, "intent": cmd, "fan_request": fan, "target_vector": target},
		}},
	})
	if err != nil {
		t.Fatal(err)
	}
	return raw
}

func TestGuidanceCommandsAndUnits(t *testing.T) {
	now := time.Now()
	balloon := map[string]any{"label": "green_balloon", "yaw_deg": -12.34, "elev_m": .47,
		"travel_m": 1.25, "age_ms": 80.5, "follow": true}
	goal := map[string]any{"label": "orange_triangle", "yaw_deg": 3.1, "elev_m": nil, "age_ms": 50}
	for _, tc := range []struct {
		cmd, phase                    string
		target                        map[string]any
		fan                           bool
		wantCmd, wantPhase, wantLabel uint8
	}{
		{"SEARCH", "balloon", nil, false, 0, 0, 255},
		{"TRACK", "balloon", balloon, false, 1, 0, 0},
		{"LOST", "balloon", balloon, false, 2, 0, 0},
		{"FAN_ON", "capture", balloon, true, 3, 1, 0},
		{"ENTER", "goal", goal, true, 4, 2, 4},
		{"AVOID", "goal", goal, false, 5, 2, 4},
	} {
		t.Run(tc.cmd, func(t *testing.T) {
			v, g := normalize(guidanceFixture(t, tc.cmd, tc.phase, "camera", tc.target, tc.fan), now)
			if !v.Ready || *v.Phase != "search" || v.Fan == nil || *v.Fan != tc.fan ||
				!g.Ready || g.Cmd != tc.cmd || g.Phase != tc.phase || g.Seq != 101 {
				t.Fatal("display and guidance identities", v, g)
			}
			e, ok := g.motorFrame(now.Add(22*time.Millisecond), 3, 5, 0x1337)
			if !ok || e.Cmd != tc.wantCmd || e.Phase != tc.wantPhase || e.Label != tc.wantLabel ||
				e.Flags&E2SearchLeft == 0 || (e.Flags&E2FanRequested != 0) != tc.fan ||
				e.ControlEpochLow != 0x37 {
				t.Fatal("E2 fields", e)
			}
			if _, err := EncodeE2(e); err != nil {
				t.Fatal(err)
			}
			switch tc.cmd {
			case "SEARCH":
				if e.YawCD != UnknownSigned || e.ElevCM != UnknownSigned || e.TravelCM != UnknownAge || e.AgeMS != UnknownAge ||
					e.Lost100MS != UnknownLost || e.Flags&(E2YawValid|E2ElevValid|E2TravelValid|E2FollowFresh) != 0 {
					t.Fatal("missing geometry was invented", e)
				}
			case "TRACK", "FAN_ON":
				if e.YawCD != -1234 || e.ElevCM != 47 || e.TravelCM != 125 || e.AgeMS != 102 || e.Flags&E2FollowFresh == 0 {
					t.Fatal("scaled geometry", e)
				}
			case "LOST":
				if e.Lost100MS != 3 || e.Flags&E2FollowFresh != 0 {
					t.Fatal("lost frame claimed follow", e)
				}
			case "ENTER", "AVOID":
				if e.YawCD != 310 || e.ElevCM != UnknownSigned || e.TravelCM != UnknownAge {
					t.Fatal("partial geometry", e)
				}
			}
		})
	}
}

func TestGuidanceRejectsInvalidLegacyAndStaleness(t *testing.T) {
	now := time.Now()
	fixture := guidanceFixture(t, "SEARCH", "balloon", "camera", nil, false)
	for _, test := range []struct {
		field string
		value any
	}{
		{"legacy_jsonl", "{bad json}"},
		{"legacy_jsonl", "{}\n{}"},
		{"legacy_jsonl", nil},
		{"seq", 17},
		{"intent", "TRACK"},
		{"fan_request", true},
		{"target_vector", map[string]any{"yaw_deg": 0.1}},
	} {
		t.Run(test.field, func(t *testing.T) {
			var body map[string]any
			if err := json.Unmarshal(fixture, &body); err != nil {
				t.Fatal(err)
			}
			o := obj(obj(body["flight_telemetry"])["outgoing"])
			if test.field == "legacy_jsonl" {
				o[test.field] = test.value
			} else {
				obj(o["draft_packet"])[test.field] = test.value
			}
			raw, _ := json.Marshal(body)
			v, g := normalize(raw, now)
			if !v.Ready || g.Ready {
				t.Fatal("malformed guidance should not poison display", v, g)
			}
		})
	}
	v, g := normalize(fixture, now)
	s := Source{guidance: g, vision: v, fetched: now}
	if !s.Guidance(now.Add(439*time.Millisecond)).Ready || s.Guidance(now.Add(440*time.Millisecond)).Ready ||
		!s.Snapshot(now.Add(440*time.Millisecond)).Ready {
		t.Fatal("camera guidance cutoff incorrect")
	}
	_, replay := normalize(guidanceFixture(t, "SEARCH", "balloon", "replay", nil, false), now)
	if _, ok := replay.motorFrame(now, 1, 1, 1); ok {
		t.Fatal("replay produced live E2")
	}
}

func TestESPAndVisionFitOneV5Datagram(t *testing.T) {
	s := NewServer(&recording{ok: true}, nil)
	now := time.Now()
	dev := newMotorDevice(false)
	link, err := newMotorLink(dev)
	if err != nil {
		t.Fatal(err)
	}
	defer link.Close()
	s.Motor = link
	link.cycle(now)
	s.Source = &Source{fetched: now}
	v, _ := normalize(guidanceFixture(t, "TRACK", "balloon", "camera", nil, false), now)
	v.Target = &protocol.Target{Label: "green_balloon", Box: &[4]float64{1.002, 18.3, 27, 42},
		BodyM: &[3]float64{1.423821892, .126532232, -.17139129}, YawDeg: v.AgeMS, ElevM: v.AgeMS, TravelM: v.AgeMS,
		AgeMS: v.AgeMS, Score: v.AgeMS}
	s.Source.vision = v
	id := activate(t, s, 0)
	reply := s.Handle(packet(protocol.Poll, id, 2, 0, protocol.PollPayload{}), addr, 0)
	raw, err := protocol.Marshal(make([]byte, 32), *reply)
	if err != nil || len(raw) > protocol.MaxDatagram {
		t.Fatal("status datagram", len(raw), err)
	}
	var decoded protocol.Telemetry
	if err := protocol.DecodeJSON(reply.Payload, &decoded); err != nil ||
		decoded.ESPStatus == nil || decoded.BenchOnly || decoded.Vision.Target == nil {
		t.Fatal("controller status or vision geometry lost", len(raw), decoded, err)
	}
	t.Logf("Connected telemetry with geometry takes %d bytes", len(raw))
}
