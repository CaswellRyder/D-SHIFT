package pibridge

import (
	"context"
	"dtr.local/link/protocol"
	"encoding/hex"
	"errors"
	"math"
	"net"
	"net/netip"
	"os"
	"strconv"
	"strings"
	"time"
)

type challenge struct {
	source  netip.AddrPort
	nonce   string
	session protocol.SessionID
	created uint64
}

const (
	autoConsentStartMS = 300
	autoConsentLeaseMS = 600
)

type Server struct {
	mode            string
	autoRequestedAt uint64
	autoConsentedAt uint64
	autoConsented   bool
	armHold         bool
	estopEpoch      uint64
	resetEpoch      uint64
	disarmEpoch     uint64
	modeDigest      string
	modeReceipt     protocol.Receipt
	estop           bool
	paused          bool
	epoch           uint64
	safetyDigest    string
	safetyReceipt   protocol.Receipt
	Recorder        Recorder
	Source          *Source
	Motor           *MotorLink
	start           time.Time
	pending         []challenge
	rateStart       uint64
	rate            int
	owner           netip.AddrPort
	session         protocol.SessionID
	last            uint64
	seq             map[protocol.Kind]uint64
	manual          protocol.ManualState
	manualFan       string
	manualAt        uint64
	mission         *protocol.MissionState
	missionDigest   string
	missionReceipt  protocol.Receipt
}

func NewServer(r Recorder, source *Source) *Server {
	s := NewUnpausedBenchServer(r, source)
	s.paused = true
	s.epoch = 1
	s.manual.Reason = "startup_pause"
	return s
}

func NewPausedServer(r Recorder, source *Source) *Server {
	return NewServer(r, source)
}

// NewUnpausedBenchServer preserves the explicit recording-only startup option.
func NewUnpausedBenchServer(r Recorder, source *Source) *Server {
	return &Server{Recorder: r, Source: source, mode: "manual", start: time.Now(), seq: make(map[protocol.Kind]uint64)}
}
func (s *Server) neutral(now uint64, reason string) {
	s.armHold = false
	s.manualFan = ""
	if s.manual.Hold {
		s.Recorder.Manual(Event{Kind: "neutral", TickMS: now, Reason: reason, BenchOnly: true})
		s.manual.Hold = false
		s.manual.Axes = nil
		s.manual.Reason = reason
	}
}
func (s *Server) clearAuto() {
	s.mode = "manual"
	s.autoConsented = false
	s.autoConsentedAt = 0
	s.autoRequestedAt = 0
}

func (s *Server) pause(now uint64, reason string) {
	if !s.paused || s.mode == "auto" {
		s.epoch++
	}
	s.neutral(now, reason)
	s.manual.Reason = reason
	s.clearAuto()
	s.paused = true
}

func (s *Server) Advance(now uint64) {
	if s.Motor != nil && !s.paused && s.epoch != 0 {
		if s.Motor.syncBarrier() == s.epoch {
			s.pause(now, "controller_sync")
		} else if s.Motor.pauseBarrier() == s.epoch {
			s.pause(now, "controller_paused")
		}
	}
	if s.manual.Hold && now-s.manualAt >= protocol.ManualTimeoutMS {
		s.neutral(now, "manual_expired")
	}
	if s.mode == "auto" && (!s.Recorder.Healthy() ||
		(!s.autoConsented && now-s.autoRequestedAt >= autoConsentStartMS) ||
		(s.autoConsented && now-s.autoConsentedAt >= autoConsentLeaseMS)) {
		s.pause(now, "auto_consent_expired")
	}
	if s.session != (protocol.SessionID{}) && now-s.last >= protocol.SessionTimeoutMS {
		s.pause(now, "session_expired")
		s.session = protocol.SessionID{}
		s.seq = make(map[protocol.Kind]uint64)
		s.mission = nil
	}
	s.updateMotor(now)
}
func response(kind protocol.Kind, p protocol.Packet, now uint64, value any) *protocol.Packet {
	raw, e := protocol.JSON(value)
	if e != nil {
		return nil
	}
	return &protocol.Packet{Kind: kind, Sequence: p.Sequence, Session: p.Session, TickMS: now, Payload: raw}
}
func (s *Server) Handle(p protocol.Packet, source netip.AddrPort, now uint64) *protocol.Packet {
	s.Advance(now)
	defer s.updateMotor(now)
	if p.Kind == protocol.Hello {
		var h protocol.HelloPayload
		if protocol.DecodeJSON(p.Payload, &h) != nil || p.Sequence != 0 || p.TickMS != 0 || p.Session != (protocol.SessionID{}) {
			return nil
		}
		nonce, e := hex.DecodeString(h.Nonce)
		if e != nil || len(nonce) != 16 {
			return nil
		}
		kept := s.pending[:0]
		for _, c := range s.pending {
			if now-c.created < 1000 {
				kept = append(kept, c)
			}
		}
		s.pending = kept
		for _, c := range s.pending {
			if c.source == source && c.nonce == h.Nonce {
				p.Session = c.session
				return response(protocol.Welcome, p, now, protocol.WelcomePayload{Nonce: h.Nonce, BenchOnly: true})
			}
		}
		if now-s.rateStart >= 1000 {
			s.rateStart = now
			s.rate = 0
		}
		if len(s.pending) >= 4 || s.rate >= 8 {
			return nil
		}
		id, e := protocol.NewSession()
		if e != nil {
			return nil
		}
		s.rate++
		s.pending = append(s.pending, challenge{source, h.Nonce, id, now})
		p.Session = id
		return response(protocol.Welcome, p, now, protocol.WelcomePayload{Nonce: h.Nonce, BenchOnly: true})
	}
	if p.Sequence == 0 || p.Sequence > protocol.MaxSequence || p.TickMS > now || now-p.TickMS > protocol.FreshMS {
		return nil
	}
	if p.Kind != protocol.Poll && p.Kind != protocol.Manual && p.Kind != protocol.Mission && p.Kind != protocol.Safety && p.Kind != protocol.Mode {
		return nil
	}
	if s.session == (protocol.SessionID{}) {
		if p.Kind != protocol.Poll {
			return nil
		}
		var poll protocol.PollPayload
		if protocol.DecodeJSON(p.Payload, &poll) != nil || poll.AutoEpoch != nil {
			return nil
		}
		valid := false
		for _, c := range s.pending {
			if c.session == p.Session && c.source == source && now-c.created < 1000 {
				valid = true
			}
		}
		if !valid {
			return nil
		}
		s.session = p.Session
		s.owner = source
		s.pending = nil
		s.manual = protocol.ManualState{Reason: "new_session"}
		s.seq = make(map[protocol.Kind]uint64)
	}
	if p.Session != s.session || source != s.owner {
		return nil
	}
	var digest string
	if p.Kind != protocol.Poll {
		digest = protocol.Digest(p.Payload)
	}
	if p.Kind == protocol.Safety && p.Sequence == s.seq[protocol.Safety] {
		if digest != s.safetyDigest {
			return nil
		}
		return response(protocol.SafetyAck, p, now, s.safetyReceipt)
	}
	if p.Kind == protocol.Mission && p.Sequence == s.seq[protocol.Mission] {
		if digest != s.missionDigest {
			return nil
		}
		return response(protocol.MissionAck, p, now, s.missionReceipt)
	}
	if p.Kind == protocol.Mode && p.Sequence == s.seq[protocol.Mode] {
		if digest != s.modeDigest {
			return nil
		}
		return response(protocol.ModeAck, p, now, s.modeReceipt)
	}
	if p.Sequence <= s.seq[p.Kind] {
		return nil
	}
	switch p.Kind {
	case protocol.Safety:
		var v protocol.SafetyPayload
		if protocol.DecodeJSON(p.Payload, &v) != nil || !validSafetyAction(v.Action) {
			return nil
		}
		if v.Action == "stop" {
			v.Action = "pause"
		}
		r := protocol.Receipt{Status: protocol.StatusRejected, Code: "epoch", Digest: digest, BenchOnly: true}
		stopping := v.Action == "pause" || v.Action == "estop" || v.Action == "disarm"
		estopped := s.estop || (s.Motor != nil && s.Motor.ESPEstopped())
		if stopping || (v.Epoch == s.epoch && s.epoch < protocol.MaxSequence &&
			((v.Action == "reset" && estopped) || (v.Action == "resume" && !estopped))) {
			switch v.Action {
			case "pause", "estop", "disarm":
				s.neutral(now, v.Action)
				s.manual.Reason = v.Action
				s.clearAuto()
				s.paused = true
				if s.epoch < protocol.MaxSequence {
					s.epoch++
				}
				if v.Action == "estop" {
					s.estop = true
					s.estopEpoch = s.epoch
				}
				if v.Action == "disarm" {
					s.disarmEpoch = s.epoch
				}
			}
			r.Status, r.Code = protocol.StatusBusy, "journal"
			if s.recordSafety(Event{Kind: "safety", TickMS: now, Sequence: p.Sequence, Value: v, BenchOnly: true}) {
				r.Status, r.Code = protocol.StatusQueued, ""
				switch v.Action {
				case "reset":
					s.neutral(now, v.Action)
					s.clearAuto()
					s.estop, s.paused = false, true
					s.epoch++
					s.resetEpoch = s.epoch
				case "resume":
					s.paused = false
					s.epoch++
				}
			}
		}
		s.fillReceipt(&r)
		s.seq[p.Kind], s.last = p.Sequence, now
		s.safetyDigest, s.safetyReceipt = digest, r
		return response(protocol.SafetyAck, p, now, r)
	case protocol.Mode:
		var v protocol.ModePayload
		if protocol.DecodeJSON(p.Payload, &v) != nil || (v.Mode != "manual" && v.Mode != "auto") {
			return nil
		}
		r := protocol.Receipt{Status: protocol.StatusRejected, Code: "inhibited", Digest: digest, BenchOnly: true}
		event := Event{Kind: "mode", TickMS: now, Sequence: p.Sequence, Value: v, BenchOnly: true}
		switch {
		case s.epoch >= protocol.MaxSequence:
			r.Code = "epoch"
		case v.Mode == "manual":
			s.neutral(now, "manual_mode")
			s.clearAuto()
			s.epoch++
			r.Status, r.Code = protocol.StatusBusy, "journal"
			if s.recordSafety(event) {
				r.Status, r.Code = protocol.StatusQueued, ""
			}
		case v.Epoch != s.epoch:
			r.Code = "epoch"
		case s.mode == "auto":
			r.Code = "already_auto"
		case !s.paused && !s.estop && !(s.manual.Hold && s.manual.Axes != nil && (*s.manual.Axes != [4]float64{} || s.armHold)):
			r.Status, r.Code = protocol.StatusBusy, "journal"
			if s.Recorder.Healthy() && s.recordSafety(event) {
				s.neutral(now, "auto_requested")
				s.clearAuto()
				s.mode = "auto"
				s.epoch++
				s.autoRequestedAt = now
				r.Status, r.Code = protocol.StatusQueued, ""
			}
		}
		s.fillReceipt(&r)
		s.seq[p.Kind], s.last = p.Sequence, now
		s.modeDigest, s.modeReceipt = digest, r
		return response(protocol.ModeAck, p, now, r)
	case protocol.Poll:
		var poll protocol.PollPayload
		if protocol.DecodeJSON(p.Payload, &poll) != nil {
			return nil
		}
		s.seq[p.Kind], s.last = p.Sequence, now
		if s.mode == "auto" {
			if poll.AutoEpoch != nil && *poll.AutoEpoch == s.epoch {
				s.autoConsented, s.autoConsentedAt = true, now
			} else if s.autoConsented {
				s.pause(now, "auto_consent_withdrawn")
			}
		}
		t := s.telemetry(now)
		out := response(protocol.TelemetryReply, p, now, t)
		if out == nil || len(out.Payload) > protocol.MaxPayload {
			t.Vision.Target = withoutGeometry(t.Vision.Target)
			t.Vision.Avoid = withoutGeometry(t.Vision.Avoid)
			out = response(protocol.TelemetryReply, p, now, t)
		}
		if out == nil || len(out.Payload) > protocol.MaxPayload {
			// Full float64 precision can still crowd out the summary. Limit
			// display precision only after trying the full-precision summary.
			compactTarget(t.Vision.Target)
			compactTarget(t.Vision.Avoid)
			t.Vision.FPS = compactVisionNumber(t.Vision.FPS)
			t.Vision.AgeMS = compactAgeMS(t.Vision.AgeMS)
			if t.Manual.Axes != nil {
				axes := *t.Manual.Axes
				for i, axis := range axes {
					axes[i] = math.Round(axis*1000) / 1000
				}
				t.Manual.Axes = &axes
			}
			out = response(protocol.TelemetryReply, p, now, t)
		}
		if (out == nil || len(out.Payload) > protocol.MaxPayload) && t.ESPStatus != nil && t.ESPStatus.Diag != nil {
			diag := *t.ESPStatus.Diag
			if diag.GPR != nil {
				diag.GPR = nil
				t.ESPStatus.Diag = &diag
				out = response(protocol.TelemetryReply, p, now, t)
			}
			if out == nil || len(out.Payload) > protocol.MaxPayload {
				t.ESPStatus.Diag = nil
				out = response(protocol.TelemetryReply, p, now, t)
			}
		}
		if (out == nil || len(out.Payload) > protocol.MaxPayload) && t.Vision.Target != nil && t.Vision.Avoid != nil {
			// Keep the detection selected by the current vision intent when
			// both summaries still exceed the packet budget.
			if t.Vision.Intent != nil && *t.Vision.Intent == "AVOID" {
				t.Vision.Target = nil
			} else {
				t.Vision.Avoid = nil
			}
			out = response(protocol.TelemetryReply, p, now, t)
		}
		if out == nil || len(out.Payload) > protocol.MaxPayload {
			t.Vision = protocol.Vision{Source: "unavailable", Error: "size_limit"}
			out = response(protocol.TelemetryReply, p, now, t)
		}
		return out
	case protocol.Manual:
		var m protocol.ManualPayload
		if protocol.DecodeJSON(p.Payload, &m) != nil {
			return nil
		}
		axes := [4]float64{m.Forward, m.Right, m.Up, m.Yaw}
		if m.Fan != "" && m.Fan != "off" && m.Fan != "suction" && m.Fan != "blow" {
			return nil
		}
		fanActive := m.Fan == "suction" || m.Fan == "blow"
		if !m.Hold && fanActive {
			return nil
		}
		for _, x := range axes {
			if math.IsNaN(x) || math.IsInf(x, 0) || x < -1 || x > 1 || (!m.Hold && x != 0) {
				return nil
			}
		}
		if m.ArmHold && (!m.Hold || axes != [4]float64{} || fanActive) {
			return nil
		}
		r := protocol.Receipt{Status: protocol.StatusBusy, Code: "journal", Digest: digest, BenchOnly: true}
		if s.estop || s.paused || m.Epoch != s.epoch || (s.mode == "auto" && m.ArmHold) {
			r.Status, r.Code = protocol.StatusRejected, "inhibited"
		} else {
			if s.mode == "auto" && m.Hold && (axes != [4]float64{} || fanActive) {
				s.neutral(now, "manual_takeover")
				s.clearAuto()
				s.epoch++
			}
			if s.Recorder.Healthy() && s.Recorder.Manual(Event{Kind: "manual", TickMS: now, Sequence: p.Sequence, Value: m, BenchOnly: true}) {
				r.Status, r.Code = protocol.StatusQueued, ""
				s.manual = protocol.ManualState{Received: true, Sequence: p.Sequence, Hold: m.Hold, Axes: &axes}
				s.manualAt, s.armHold = now, m.ArmHold
				if fanActive {
					s.manualFan = m.Fan
				} else {
					s.manualFan = ""
				}
			} else if !m.Hold {
				s.neutral(now, "manual_release")
			}
		}
		s.fillReceipt(&r)
		s.seq[p.Kind], s.last = p.Sequence, now
		return response(protocol.ManualAck, p, now, r)
	case protocol.Mission:
		var m protocol.MissionPayload
		if protocol.DecodeJSON(p.Payload, &m) != nil {
			return nil
		}
		args, e := hex.DecodeString(m.Args)
		if e != nil || len(args) > 48 {
			return nil
		}
		r := protocol.Receipt{Status: protocol.StatusBusy, Digest: digest, BenchOnly: true, Epoch: s.epoch, BenchEstop: s.estop, BenchPaused: s.paused}
		if s.estop || s.paused || m.Epoch != s.epoch {
			r.Status = protocol.StatusRejected
			r.Code = "inhibited"
		} else if s.Recorder.Healthy() && s.Recorder.Mission(Event{Kind: "mission", TickMS: now, Sequence: p.Sequence, Value: m, BenchOnly: true}) {
			r.Status = protocol.StatusQueued
		}
		s.seq[p.Kind] = p.Sequence
		s.last = now
		s.missionDigest = digest
		s.missionReceipt = r
		s.mission = &protocol.MissionState{Sequence: p.Sequence, Status: r.Status}
		return response(protocol.MissionAck, p, now, r)
	}
	return nil
}
func validSafetyAction(action string) bool {
	switch action {
	case "stop", "pause", "resume", "estop", "reset", "disarm":
		return true
	default:
		return false
	}
}

func withoutGeometry(target *protocol.Target) *protocol.Target {
	if target == nil {
		return nil
	}
	trimmed := *target
	trimmed.Box, trimmed.BodyM = nil, nil
	return &trimmed
}

func compactTarget(target *protocol.Target) {
	if target == nil {
		return
	}
	target.Score = compactVisionNumber(target.Score)
	target.YawDeg = compactVisionNumber(target.YawDeg)
	target.ElevM = compactVisionNumber(target.ElevM)
	target.TravelM = compactVisionNumber(target.TravelM)
	target.AgeMS = compactAgeMS(target.AgeMS)
}

func compactAgeMS(age *float64) *float64 {
	if age == nil {
		return nil
	}
	rounded := math.Ceil(*age)
	return &rounded
}

func compactVisionNumber(value *float64) *float64 {
	if value == nil || math.Abs(*value) >= 1e12 {
		return value
	}
	rounded := math.Round(*value*1000) / 1000
	return &rounded
}

func (s *Server) recordSafety(e Event) bool {
	if q, ok := s.Recorder.(interface{ Safety(Event) bool }); ok {
		return q.Safety(e)
	}
	return s.Recorder.Mission(e)
}

func (s *Server) fillReceipt(r *protocol.Receipt) {
	r.Epoch, r.Mode = s.epoch, s.mode
	r.BenchEstop, r.BenchPaused = s.estop, s.paused
}

func (s *Server) updateMotor(now uint64) {
	if s.Motor == nil {
		return
	}
	i := motorIntent{epoch: s.epoch, mode: ESPPause, estopEpoch: s.estopEpoch, resetEpoch: s.resetEpoch, disarmEpoch: s.disarmEpoch}
	switch {
	case s.estop:
		i.mode = ESPEstop
	case !s.paused && s.session != (protocol.SessionID{}):
		i.controlDeadline = s.start.Add(time.Duration(s.last+protocol.SessionTimeoutMS) * time.Millisecond)
		if s.mode == "auto" {
			if s.autoConsented {
				i.mode = ESPAuto
				i.controlDeadline = s.start.Add(time.Duration(s.autoConsentedAt+autoConsentLeaseMS) * time.Millisecond)
			} else {
				// Keep the previous epoch neutral until the operator consents.
				i.mode, i.epoch = ESPManual, s.epoch-1
			}
		} else {
			i.mode = ESPManual
			if s.manual.Hold && s.manual.Axes != nil && s.Recorder.Healthy() && now-s.manualAt < protocol.ManualTimeoutMS {
				i.hold, i.armHold, i.axes, i.fan = true, s.armHold, *s.manual.Axes, s.manualFan
				i.manualDeadline = s.start.Add(time.Duration(s.manualAt+protocol.ManualTimeoutMS) * time.Millisecond)
			}
		}
		i.guidance = s.mode == "manual" || s.autoConsented
	}
	s.Motor.Update(i)
}

func (s *Server) telemetry(now uint64) protocol.Telemetry {
	v := protocol.Vision{Source: "unavailable", Error: "unavailable"}
	if s.Source != nil {
		v = s.Source.Snapshot(time.Now())
	}
	m := s.manual
	if m.Received {
		age := now - s.manualAt
		m.AgeMS = &age
		remaining := uint64(0)
		if m.Hold && age < protocol.ManualTimeoutMS {
			remaining = protocol.ManualTimeoutMS - age
		}
		m.ExpiresInMS = &remaining
	}
	t := protocol.Telemetry{
		BenchEstop: s.estop, BenchPaused: s.paused, ControlEpoch: s.epoch, BenchOnly: true,
		Mode: s.mode, Vision: v, Manual: m, Mission: s.mission,
		JournalOK: s.Recorder.Healthy(), ControllerStatus: "unavailable", CPUTempC: s.temperature(),
	}
	if s.Motor != nil {
		t.ESPStatus, t.ControllerStatus = s.Motor.snapshot(time.Now())
		if t.ESPStatus != nil {
			t.ESPConnected, t.BenchOnly = true, false
			t.BatteryV = t.ESPStatus.BatteryV
		}
	}
	t.AutoActive = s.mode == "auto" && s.autoConsented && (!t.ESPConnected || t.ESPStatus.Mode == "auto")
	return t
}
func cpuTemp() *float64 {
	b, e := os.ReadFile("/sys/class/thermal/thermal_zone0/temp")
	if e != nil {
		return nil
	}
	x, e := strconv.ParseFloat(strings.TrimSpace(string(b)), 64)
	if e != nil || math.IsNaN(x) || math.IsInf(x, 0) {
		return nil
	}
	x /= 1000
	return &x
}
func Listen(bind string, port uint16) (*net.UDPConn, error) {
	a, e := netip.ParseAddr(bind)
	if e != nil || a.IsUnspecified() || a.IsMulticast() {
		return nil, errors.New("bind must be explicit literal unicast IP")
	}
	return net.ListenUDP("udp", net.UDPAddrFromAddrPort(netip.AddrPortFrom(a, port)))
}
func (s *Server) Serve(ctx context.Context, conn *net.UDPConn, key []byte) error {
	motorCtx, stopMotor := context.WithCancel(ctx)
	defer stopMotor()
	if s.Motor != nil {
		s.Motor.source = s.Source
		s.updateMotor(0)
		go s.Motor.Run(motorCtx)
	}
	defer func() {
		s.neutral(uint64(time.Since(s.start).Milliseconds()), "shutdown")
		if s.Motor != nil {
			s.Motor.Update(motorIntent{mode: ESPPause, epoch: s.epoch})
		}
	}()
	buf := make([]byte, protocol.MaxDatagram+1)
	for {
		if ctx.Err() != nil {
			return nil
		}
		now := uint64(time.Since(s.start).Milliseconds())
		s.Advance(now)
		conn.SetReadDeadline(time.Now().Add(20 * time.Millisecond))
		n, addr, e := conn.ReadFromUDPAddrPort(buf)
		if e != nil {
			if ne, ok := e.(net.Error); ok && ne.Timeout() {
				continue
			}
			return e
		}
		p, e := protocol.Unmarshal(key, buf[:n])
		if e != nil {
			continue
		}
		reply := s.Handle(p, addr, uint64(time.Since(s.start).Milliseconds()))
		if reply != nil {
			wire, e := protocol.Marshal(key, *reply)
			if e == nil {
				conn.WriteToUDPAddrPort(wire, addr)
			}
		}
	}
}

func (s *Server) temperature() *float64 {
	if s.Source == nil {
		return nil
	}
	s.Source.mu.RLock()
	defer s.Source.mu.RUnlock()
	return s.Source.temp
}
