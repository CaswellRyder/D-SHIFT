// Package laptop owns the authenticated operator client.
package laptop

import (
	"context"
	"crypto/rand"
	"encoding/hex"
	"errors"
	"net"
	"net/netip"
	"strconv"
	"sync"
	"sync/atomic"
	"time"

	"dtr.local/link/protocol"
)

var ErrUnknown = errors.New("mission outcome unknown; explicit reset required")
var ErrLink = errors.New("authenticated bench link unavailable")

const launchUnavailableReason = "Autonomous launch and stabilization are unavailable. Optional ESP32 manual motor control is bench only."

const (
	linkFreshness  = 750 * time.Millisecond
	sessionTimeout = time.Duration(protocol.SessionTimeoutMS) * time.Millisecond
)

// LaunchCapability describes controller execution, independently of bench-link health.
type LaunchCapability struct {
	Available              bool   `json:"available"`
	ControllerAcknowledged bool   `json:"controller_acknowledged"`
	Reason                 string `json:"reason"`
}

func unavailableLaunch() LaunchCapability {
	return LaunchCapability{Reason: launchUnavailableReason}
}

type State struct {
	PauseRequested   bool                `json:"pause_requested"`
	PauseStatus      string              `json:"pause_status"`
	InputGeneration  string              `json:"input_generation"`
	EstopRequested   bool                `json:"estop_requested"`
	EstopStatus      string              `json:"estop_status"`
	InputInhibited   bool                `json:"input_inhibited"`
	Connected        bool                `json:"connected"`
	Telemetry        *protocol.Telemetry `json:"telemetry"`
	AgeMS            *int64              `json:"age_ms"`
	MissionUnknown   bool                `json:"mission_unknown"`
	BenchOnly        bool                `json:"bench_only"`
	Applied          bool                `json:"applied"`
	ModeRequested    string              `json:"mode_requested"`
	ModeStatus       string              `json:"mode_status"`
	ESPConnected     bool                `json:"esp_connected"`
	ControllerActual *string             `json:"controller_actual"`
	ESPStatus        *protocol.ESPStatus `json:"esp_status"`
	LocalJournalOK   *bool               `json:"local_journal_ok"`
	Launch           LaunchCapability    `json:"launch"`
}
type Client struct {
	controlMu        sync.Mutex
	paused           atomic.Bool
	pauseStatus      string
	safetyPending    atomic.Int64
	disarmPending    atomic.Bool
	autoEpoch        uint64
	modeRequested    string
	modeStatus       string
	inhibited        atomic.Bool
	generation       atomic.Uint64
	epoch            uint64
	estopStatus      string
	transportMu      sync.Mutex
	mu               sync.Mutex
	conn             *net.UDPConn
	socketMu         sync.Mutex
	closed           bool
	peer             netip.AddrPort
	waitInterface    string
	key              []byte
	session          protocol.SessionID
	seq              map[protocol.Kind]uint64
	tick             uint64
	lastSentTick     uint64
	replyAt          time.Time
	telemetry        *protocol.Telemetry
	received         time.Time
	telemetryAt      time.Time
	unknown          bool
	journal          *Journal
	rxBuf            [protocol.MaxDatagram + 1]byte
	ifaceCheckedAt   time.Time
	ifaceCheckedName string
}

func New(peer string, key []byte, journal *Journal) (*Client, error) {
	return NewOnInterface(peer, "", key, journal)
}

// NewOnInterface binds the UDP source to an IPv4 address on the selected
// interface's directly connected Pi subnet. It never falls back to Ethernet.
func newClient(peer string, key []byte, journal *Journal) (*Client, error) {
	endpoint, err := netip.ParseAddrPort(peer)
	if err != nil || endpoint.Port() == 0 || endpoint.Addr().IsUnspecified() || endpoint.Addr().IsMulticast() || len(key) != 32 {
		return nil, ErrLink
	}
	c := &Client{peer: endpoint, key: append([]byte(nil), key...), seq: make(map[protocol.Kind]uint64), journal: journal}
	var seed [8]byte
	if _, err := rand.Read(seed[:]); err != nil {
		return nil, ErrLink
	}
	var generation uint64
	for _, b := range seed {
		generation = generation<<8 | uint64(b)
	}
	c.generation.Store(generation & protocol.MaxSequence)
	return c, nil
}
func interfaceIP(name string, peer net.IP) (net.IP, error) {
	iface, err := net.InterfaceByName(name)
	if err != nil || iface.Flags&net.FlagUp == 0 || peer.To4() == nil {
		return nil, ErrLink
	}
	addresses, err := iface.Addrs()
	if err != nil {
		return nil, ErrLink
	}
	var local net.IP
	for _, address := range addresses {
		subnet, ok := address.(*net.IPNet)
		if ok && subnet.IP.To4() != nil && subnet.Contains(peer) {
			if local != nil {
				return nil, ErrLink
			}
			local = subnet.IP.To4()
		}
	}
	if local == nil {
		return nil, ErrLink
	}
	return local, nil
}

func dialInterface(endpoint netip.AddrPort, name string) (*net.UDPConn, error) {
	addr := net.UDPAddrFromAddrPort(endpoint)
	var local *net.UDPAddr
	if name != "" {
		if !endpoint.Addr().Is4() {
			return nil, ErrLink
		}
		ip, err := interfaceIP(name, addr.IP)
		if err != nil {
			return nil, err
		}
		local = &net.UDPAddr{IP: ip}
	}
	conn, err := net.DialUDP("udp", local, addr)
	if err != nil {
		return nil, ErrLink
	}
	return conn, nil
}
func NewOnInterface(peer, interfaceName string, key []byte, journal *Journal) (*Client, error) {
	c, err := newClient(peer, key, journal)
	if err != nil {
		return nil, err
	}
	c.conn, err = dialInterface(c.peer, interfaceName)
	if err != nil {
		return nil, err
	}
	return c, nil
}

// NewWaitingOnInterface keeps the local console available while Wi-Fi is away
// from the Pi subnet. Poll opens/rebinds UDP only on the configured interface.
func NewWaitingOnInterface(peer, name string, key []byte, journal *Journal) (*Client, error) {
	if name == "" {
		return New(peer, key, journal)
	}
	c, err := newClient(peer, key, journal)
	if err != nil {
		return nil, err
	}
	if _, err = net.InterfaceByName(name); err != nil || !c.peer.Addr().Is4() {
		return nil, ErrLink
	}
	c.waitInterface = name
	c.paused.Store(true)
	c.pauseStatus = "waiting_for_wifi"
	return c, nil
}
func (c *Client) Close() error {
	c.socketMu.Lock()
	c.closed = true
	conn := c.conn
	c.socketMu.Unlock()
	if conn != nil {
		return conn.Close()
	}
	return nil
}
func socketOnInterface(conn *net.UDPConn, name string) bool {
	if conn == nil {
		return false
	}
	iface, err := net.InterfaceByName(name)
	if err != nil || iface.Flags&net.FlagUp == 0 {
		return false
	}
	addresses, err := iface.Addrs()
	if err != nil {
		return false
	}
	local := conn.LocalAddr().(*net.UDPAddr).IP
	for _, address := range addresses {
		if subnet, ok := address.(*net.IPNet); ok && subnet.IP.Equal(local) {
			return true
		}
	}
	return false
}
func (c *Client) InterfaceCurrent(name string) bool {
	c.socketMu.Lock()
	conn := c.conn
	c.socketMu.Unlock()
	return socketOnInterface(conn, name)
}

// Caller holds transportMu; socketMu protects the pointer used by Safety's interrupt.
func (c *Client) replaceSocket(conn *net.UDPConn) error {
	c.socketMu.Lock()
	if c.closed {
		c.socketMu.Unlock()
		if conn != nil {
			conn.Close()
		}
		return ErrLink
	}
	old := c.conn
	c.conn = conn
	c.socketMu.Unlock()
	if old != nil {
		old.Close()
	}
	return nil
}
func (c *Client) ensureInterface() error {
	if c.waitInterface == "" {
		if c.conn == nil {
			return ErrLink
		}
		return nil
	}
	if c.conn != nil && c.ifaceCheckedName == c.waitInterface && time.Since(c.ifaceCheckedAt) < time.Second {
		return nil
	}
	if socketOnInterface(c.conn, c.waitInterface) {
		c.ifaceCheckedAt = time.Now()
		c.ifaceCheckedName = c.waitInterface
		return nil
	}
	c.ifaceCheckedAt = time.Time{}
	c.ifaceCheckedName = ""
	if c.conn != nil {
		if err := c.replaceSocket(nil); err != nil {
			return err
		}
		c.session = protocol.SessionID{}
		c.replyAt = time.Time{}
		c.received = time.Time{}
		c.telemetry = nil
		c.clearMode()
		c.generation.Add(1)
		c.paused.Store(true)
		c.pauseStatus = "waiting_for_wifi"
	}
	conn, err := dialInterface(c.peer, c.waitInterface)
	if err != nil {
		return err
	}
	if err = c.replaceSocket(conn); err != nil {
		return err
	}
	c.generation.Add(1)
	c.pauseStatus = "requested"
	return nil
}

func (c *Client) State() State {
	c.mu.Lock()
	defer c.mu.Unlock()
	s := State{BenchOnly: true, MissionUnknown: c.unknown, EstopRequested: c.inhibited.Load(), InputInhibited: c.inhibited.Load() || c.paused.Load(), PauseRequested: c.paused.Load(), PauseStatus: c.pauseStatus, EstopStatus: c.estopStatus, Launch: unavailableLaunch()}
	s.ModeRequested, s.ModeStatus = c.modeRequested, c.modeStatus
	if s.ModeRequested == "" {
		s.ModeRequested, s.ModeStatus = "manual", "clear"
	}
	if s.PauseStatus == "" {
		s.PauseStatus = "clear"
	}
	s.InputGeneration = strconv.FormatUint(c.generation.Load(), 10)
	if s.EstopStatus == "" {
		s.EstopStatus = "clear"
	}
	if c.journal != nil {
		ok := c.journal.OK()
		s.LocalJournalOK = &ok
	}
	if !c.received.IsZero() {
		age := time.Since(c.received).Milliseconds()
		s.AgeMS = &age
		if age < linkFreshness.Milliseconds() && c.telemetry != nil && c.session != (protocol.SessionID{}) {
			s.Connected = true
			t := *c.telemetry
			if t.Vision.AgeMS != nil {
				// Include the full request/response interval conservatively, then
				// advance the source age while this snapshot remains cached.
				x := *t.Vision.AgeMS + float64(time.Since(c.telemetryAt).Milliseconds())
				t.Vision.AgeMS = &x
			}
			if t.Vision.AgeMS == nil || *t.Vision.AgeMS < 0 || *t.Vision.AgeMS > 2000 || !t.Vision.Ready {
				t.Vision.Ready = false
				t.Vision.Target, t.Vision.Avoid = nil, nil
				if t.Vision.Error == "" {
					t.Vision.Error = "stale"
				}
			}
			t.ESPStatus = c.currentESP()
			t.ESPConnected = t.ESPStatus != nil
			t.BenchOnly = !t.ESPConnected
			if !t.ESPConnected {
				t.BatteryV = nil
				if c.telemetry.ESPConnected {
					t.ControllerStatus = "disconnected"
					t.AutoActive = false
				}
			}
			s.ESPStatus, s.ESPConnected, s.BenchOnly = t.ESPStatus, t.ESPConnected, t.BenchOnly
			if s.ESPStatus != nil {
				s.ControllerActual = &s.ESPStatus.Mode
				if s.ESPStatus.EstopLatched {
					s.EstopRequested, s.InputInhibited, s.EstopStatus = true, true, "confirmed"
				}
			}
			s.Telemetry = &t
			if s.ModeRequested == "auto" && s.ModeStatus == "confirmed" && !t.AutoActive {
				s.ModeStatus = "unknown"
			}
		}
	}
	if !s.Connected && s.ModeStatus != "clear" {
		s.ModeStatus = "unknown"
	}
	return s
}

func (c *Client) currentESP() *protocol.ESPStatus {
	if c.telemetry == nil || c.telemetry.ESPStatus == nil || c.session == (protocol.SessionID{}) {
		return nil
	}
	status := *c.telemetry.ESPStatus
	elapsed := uint64(max(0, time.Since(c.received).Milliseconds()))
	limit := uint64(linkFreshness.Milliseconds())
	if status.AgeMS >= limit || elapsed >= limit-status.AgeMS {
		return nil
	}
	status.AgeMS += elapsed
	if status.Diag != nil && status.Diag.OK {
		diag := *status.Diag
		diag.AgeMS += elapsed
		status.Diag = &diag
	}
	return &status
}

func (c *Client) clearMode() {
	c.autoEpoch = 0
	c.modeRequested, c.modeStatus = "manual", "clear"
}

func (c *Client) Reset() {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.unknown = false
	c.record("operator_reset", nil)
}
func (c *Client) record(event string, receipt *protocol.Receipt) {
	if c.journal != nil {
		c.journal.Record(event, receipt)
	}
}

// The caller owns transportMu and holds mu. Release the state lock while
// waiting on the socket so State remains available even on a dead link.
func (c *Client) exchange(ctx context.Context, p protocol.Packet, want protocol.Kind, budget time.Duration, retry bool) (protocol.Packet, time.Time, time.Time, error) {
	c.mu.Unlock()
	defer c.mu.Lock()
	generation := c.generation.Load()
	if expected, ok := ctx.Value(exchangeGenerationKey{}).(uint64); ok {
		generation = expected
	}
	start := time.Now()
	deadline := start.Add(budget)
	if d, ok := ctx.Deadline(); ok && d.Before(deadline) {
		deadline = d
	}
	wire, err := protocol.Marshal(c.key, p)
	if err != nil {
		return protocol.Packet{}, start, time.Time{}, ErrLink
	}
	next := start
	for time.Now().Before(deadline) {
		if generation != c.generation.Load() || ((p.Kind == protocol.Manual || p.Kind == protocol.Mission) && c.safetyPending.Load() > 0) {
			return protocol.Packet{}, start, time.Time{}, ErrLink
		}
		if ctx.Err() != nil {
			return protocol.Packet{}, start, time.Time{}, ctx.Err()
		}
		if !time.Now().Before(next) {
			if !time.Now().Before(deadline) || ctx.Err() != nil {
				break
			}
			if _, err = c.conn.Write(wire); err != nil {
				return protocol.Packet{}, start, time.Time{}, ErrLink
			}
			if retry {
				next = time.Now().Add(100 * time.Millisecond)
			} else {
				next = deadline
			}
		}
		readUntil := deadline
		if next.Before(readUntil) {
			readUntil = next
		}
		c.conn.SetReadDeadline(readUntil)
		if generation != c.generation.Load() {
			return protocol.Packet{}, start, time.Time{}, ErrLink
		}
		n, err := c.conn.Read(c.rxBuf[:])
		received := time.Now()
		if err != nil {
			if ne, ok := err.(net.Error); ok && ne.Timeout() {
				continue
			}
			c.ifaceCheckedAt = time.Time{}
			return protocol.Packet{}, start, time.Time{}, ErrLink
		}
		r, err := protocol.Unmarshal(c.key, c.rxBuf[:n])
		if err != nil || r.Kind != want || r.Sequence != p.Sequence {
			continue
		}
		if want != protocol.Welcome && r.Session != p.Session {
			continue
		}
		if want == protocol.MissionAck || want == protocol.ManualAck || want == protocol.SafetyAck || want == protocol.ModeAck {
			var ack protocol.Receipt
			if protocol.DecodeJSON(r.Payload, &ack) != nil || ack.Digest != protocol.Digest(p.Payload) || !ack.BenchOnly || ack.Applied ||
				(want == protocol.ModeAck && ack.Mode != "manual" && ack.Mode != "auto") || (ack.Status != protocol.StatusQueued && ack.Status != protocol.StatusBusy && ack.Status != protocol.StatusRejected) {
				continue
			}
		}
		if !received.Before(deadline) {
			break
		}
		if generation != c.generation.Load() {
			return protocol.Packet{}, start, time.Time{}, ErrLink
		}
		return r, start, received, nil
	}
	return protocol.Packet{}, start, time.Time{}, ErrLink
}
func (c *Client) hello(ctx context.Context) error {
	var nonce [16]byte
	if _, err := rand.Read(nonce[:]); err != nil {
		return ErrLink
	}
	ns := hex.EncodeToString(nonce[:])
	raw, _ := protocol.JSON(protocol.HelloPayload{Nonce: ns})
	r, _, received, err := c.exchange(ctx, protocol.Packet{Kind: protocol.Hello, Payload: raw}, protocol.Welcome, 200*time.Millisecond, false)
	if err != nil {
		return err
	}
	var w protocol.WelcomePayload
	if protocol.DecodeJSON(r.Payload, &w) != nil || w.Nonce != ns || !w.BenchOnly || w.Applied || r.Session == (protocol.SessionID{}) {
		return ErrLink
	}
	c.clearMode()
	c.session = r.Session
	c.seq = make(map[protocol.Kind]uint64)
	c.lastSentTick = 0
	c.tick, c.replyAt = r.TickMS, received
	return nil
}
func (c *Client) packet(kind protocol.Kind, v any) (protocol.Packet, error) {
	if c.seq[kind] >= protocol.MaxSequence {
		return protocol.Packet{}, ErrLink
	}
	c.seq[kind]++
	raw, err := protocol.JSON(v)
	elapsed := uint64(max(0, time.Since(c.replyAt).Milliseconds()))
	tick := c.tick + min(elapsed, ^uint64(0)-c.tick)
	c.lastSentTick = max(c.lastSentTick, tick)
	return protocol.Packet{Kind: kind, Sequence: c.seq[kind], Session: c.session, TickMS: c.lastSentTick, Payload: raw}, err
}
func (c *Client) poll(ctx context.Context) error {
	v := protocol.PollPayload{}
	if c.autoEpoch != 0 && c.safetyPending.Load() == 0 {
		v.AutoEpoch = &c.autoEpoch
	}
	p, err := c.packet(protocol.Poll, v)
	if err != nil {
		return err
	}
	r, sent, received, err := c.exchange(ctx, p, protocol.TelemetryReply, 200*time.Millisecond, false)
	if err != nil {
		return err
	}
	var t protocol.Telemetry
	if protocol.DecodeJSON(r.Payload, &t) != nil || t.Applied ||
		(t.Mode != "manual" && t.Mode != "auto") || (t.AutoActive && t.Mode != "auto") ||
		t.BenchOnly == t.ESPConnected || t.ESPConnected != (t.ESPStatus != nil) ||
		(t.ESPStatus != nil && !t.ESPStatus.Connected) {
		return ErrLink
	}
	c.tick, c.replyAt = r.TickMS, received
	c.epoch = t.ControlEpoch
	if t.BenchPaused {
		c.paused.Store(true)
		c.pauseStatus = "confirmed"
	}
	if t.BenchEstop {
		c.inhibited.Store(true)
		c.estopStatus = "confirmed"
	}
	switch {
	case t.BenchPaused || t.BenchEstop:
		c.clearMode()
	case c.modeRequested == "auto" && c.autoEpoch == t.ControlEpoch && t.Mode == "auto":
		c.modeStatus = "requested"
		if t.AutoActive {
			c.modeStatus = "confirmed"
		}
	case t.Mode == "manual" && c.modeRequested == "manual" && (c.modeStatus == "requested" || c.modeStatus == "unknown"):
		c.modeStatus = "confirmed"
	case t.Mode == "manual" && c.modeRequested == "auto":
		c.clearMode()
	}
	c.telemetry = &t
	c.telemetryAt = sent
	c.received = received
	return nil
}
func (c *Client) connect(ctx context.Context) error {
	generation := c.generation.Load()
	if expected, ok := ctx.Value(exchangeGenerationKey{}).(uint64); ok {
		generation = expected
	}
	ctx = context.WithValue(ctx, exchangeGenerationKey{}, generation)
	deadline := time.Now().Add(3 * time.Second)
	if d, ok := ctx.Deadline(); ok && d.Before(deadline) {
		deadline = d
	}
	ctx, cancel := context.WithDeadline(ctx, deadline)
	defer cancel()
	for ctx.Err() == nil {
		if generation != c.generation.Load() {
			return ErrLink
		}
		if (c.session != (protocol.SessionID{}) || c.hello(ctx) == nil) && c.poll(ctx) == nil {
			return nil
		}
		c.expireSession()
		if generation != c.generation.Load() || c.safetyPending.Load() > 0 {
			return ErrLink
		}
		c.mu.Unlock()
		select {
		case <-ctx.Done():
		case <-time.After(50 * time.Millisecond):
		}
		c.mu.Lock()
	}
	return ErrLink
}
func (c *Client) Poll(ctx context.Context) error {
	if c.safetyPending.Load() > 0 {
		return ErrLink
	}
	c.transportMu.Lock()
	defer c.transportMu.Unlock()
	c.mu.Lock()
	defer c.mu.Unlock()
	if c.safetyPending.Load() > 0 {
		return ErrLink
	}
	if err := c.ensureInterface(); err != nil {
		return err
	}
	ctx = context.WithValue(ctx, exchangeGenerationKey{}, c.generation.Load())
	if c.safetyPending.Load() > 0 {
		return ErrLink
	}
	return c.connectOrPoll(ctx)
}
func (c *Client) Run(ctx context.Context) {
	ticker := time.NewTicker(200 * time.Millisecond)
	defer ticker.Stop()
	for {
		_ = c.Poll(ctx)
		select {
		case <-ctx.Done():
			return
		case <-ticker.C:
		}
	}
}

type manualGenerationKey struct{}
type exchangeGenerationKey struct{}

// WithControlGeneration binds an explicit operator action to the state it observed.
func WithControlGeneration(ctx context.Context, generation string) (context.Context, error) {
	value, err := strconv.ParseUint(generation, 10, 64)
	if err != nil {
		return nil, errors.New("fresh input generation required")
	}
	return context.WithValue(ctx, manualGenerationKey{}, value), nil
}

func (c *Client) command(ctx context.Context, kind protocol.Kind, v any) (protocol.Receipt, error) {
	generation := c.generation.Load()
	ctx = context.WithValue(ctx, exchangeGenerationKey{}, generation)
	if expected, ok := ctx.Value(manualGenerationKey{}).(uint64); ok && expected != generation {
		return protocol.Receipt{}, errors.New("old manual input generation")
	}
	c.transportMu.Lock()
	defer c.transportMu.Unlock()
	c.mu.Lock()
	defer c.mu.Unlock()
	if generation != c.generation.Load() || (c.inhibited.Load() || c.paused.Load()) || c.safetyPending.Load() > 0 {
		return protocol.Receipt{}, errors.New("bench input inhibited")
	}
	if ctx.Err() != nil {
		return protocol.Receipt{}, ctx.Err()
	}
	if kind == protocol.Mission && c.unknown {
		return protocol.Receipt{}, ErrUnknown
	}
	if c.journal != nil && !c.journal.OK() {
		return protocol.Receipt{}, errors.New("journal unavailable")
	}
	c.expireSession()
	modeNeedsPoll := kind == protocol.Mode && (c.telemetry == nil || time.Since(c.received) >= time.Duration(protocol.FreshMS)*time.Millisecond)
	staleThreshold := 100 * time.Millisecond
	if kind == protocol.Manual {
		staleThreshold = 450 * time.Millisecond
	}
	if c.session == (protocol.SessionID{}) || time.Since(c.replyAt) > staleThreshold || modeNeedsPoll {
		// A manual sample belongs to this operator instant. Never hold it through
		// reconnect; polling may reconnect separately and the operator must sample again.
		if kind == protocol.Manual || kind == protocol.Mode {
			if c.session == (protocol.SessionID{}) {
				return protocol.Receipt{}, ErrLink
			}
			if err := c.poll(ctx); err != nil {
				c.expireSession()
				return protocol.Receipt{}, err
			}
		} else if err := c.connectOrPoll(ctx); err != nil {
			return protocol.Receipt{}, err
		}
	}
	if kind == protocol.Mode && (c.telemetry == nil || time.Since(c.received) >= time.Duration(protocol.FreshMS)*time.Millisecond) {
		return protocol.Receipt{}, ErrLink
	}
	if generation != c.generation.Load() || (c.inhibited.Load() || c.paused.Load()) || c.safetyPending.Load() > 0 {
		return protocol.Receipt{}, errors.New("bench input inhibited")
	}
	switch value := v.(type) {
	case protocol.ManualPayload:
		value.Epoch = c.epoch
		v = value
	case protocol.MissionPayload:
		value.Epoch = c.epoch
		v = value
	case protocol.ModePayload:
		value.Epoch = c.epoch
		v = value
	}
	p, err := c.packet(kind, v)
	if err != nil {
		return protocol.Receipt{}, err
	}
	want := protocol.ManualAck
	switch kind {
	case protocol.Mission:
		want = protocol.MissionAck
	case protocol.Mode:
		want = protocol.ModeAck
		c.modeRequested, c.modeStatus = "auto", "requested"
	}
	r, _, received, err := c.exchange(ctx, p, want, 200*time.Millisecond, kind != protocol.Manual)
	if err == nil {
		var receipt protocol.Receipt
		err = protocol.DecodeJSON(r.Payload, &receipt)
		if err == nil && receipt.Digest == protocol.Digest(p.Payload) && receipt.BenchOnly && !receipt.Applied && (receipt.Status == protocol.StatusQueued || receipt.Status == protocol.StatusBusy || receipt.Status == protocol.StatusRejected) {
			c.tick, c.replyAt = r.TickMS, received
			if receipt.Mode != "" {
				c.epoch = receipt.Epoch
			}
			c.record("receipt", &receipt)
			if kind == protocol.Mode {
				switch {
				case receipt.Status == protocol.StatusQueued && receipt.Mode == "auto" && receipt.Epoch != 0:
					c.autoEpoch = receipt.Epoch
					_ = c.poll(ctx)
				case c.autoEpoch == 0:
					c.clearMode()
				}
			} else if kind == protocol.Manual && receipt.Mode == "manual" && c.modeRequested == "auto" {
				c.autoEpoch = 0
				c.modeRequested, c.modeStatus = "manual", "requested"
			}
			return receipt, nil
		}
		err = ErrLink
	}
	c.expireSession()
	if kind == protocol.Mode || (kind == protocol.Manual && c.autoEpoch != 0 && takingOver(v.(protocol.ManualPayload))) {
		c.autoEpoch = 0
		c.modeStatus = "unknown"
	}
	if kind == protocol.Mission {
		c.unknown = true
		c.record("mission_unknown", nil)
		return protocol.Receipt{}, ErrUnknown
	}
	return protocol.Receipt{}, err
}
func (c *Client) connectOrPoll(ctx context.Context) error {
	c.expireSession()
	if c.session == (protocol.SessionID{}) {
		if err := c.ensureInterface(); err != nil {
			return err
		}
		return c.connect(ctx)
	}
	err := c.poll(ctx)
	c.expireSession()
	return err
}

func (c *Client) expireSession() {
	if c.session != (protocol.SessionID{}) && time.Since(c.replyAt) >= sessionTimeout {
		c.session = protocol.SessionID{}
		c.clearMode()
	}
}
func (c *Client) Manual(ctx context.Context, p protocol.ManualPayload) (protocol.Receipt, error) {
	ctx, cancel := context.WithTimeout(ctx, 250*time.Millisecond)
	defer cancel()
	if !ValidManual(p) {
		return protocol.Receipt{}, errors.New("invalid manual sample")
	}
	return c.command(ctx, protocol.Manual, p)
}
func (c *Client) Mission(ctx context.Context, p protocol.MissionPayload) (protocol.Receipt, error) {
	if len(p.Args) > 96 {
		return protocol.Receipt{}, errors.New("invalid mission")
	}
	if _, err := hex.DecodeString(p.Args); err != nil {
		return protocol.Receipt{}, errors.New("invalid mission")
	}
	return c.command(ctx, protocol.Mission, p)
}
func (c *Client) Mode(ctx context.Context, mode string) (protocol.Receipt, error) {
	switch mode {
	case "manual":
		return c.safety(ctx, "mode_manual")
	case "auto":
		if _, ok := ctx.Value(manualGenerationKey{}).(uint64); !ok {
			return protocol.Receipt{}, errors.New("fresh input generation required")
		}
		return c.command(ctx, protocol.Mode, protocol.ModePayload{Mode: mode})
	default:
		return protocol.Receipt{}, errors.New("invalid mode")
	}
}

func takingOver(p protocol.ManualPayload) bool {
	return p.Hold && (p.Forward != 0 || p.Right != 0 || p.Up != 0 || p.Yaw != 0 || p.Fan == "suction" || p.Fan == "blow")
}

func ValidManual(p protocol.ManualPayload) bool {
	if p.Fan != "" && p.Fan != "off" && p.Fan != "suction" && p.Fan != "blow" {
		return false
	}
	if !p.Hold && p.Fan != "" && p.Fan != "off" {
		return false
	}
	if p.ArmHold && (!p.Hold || takingOver(p)) {
		return false
	}
	for _, v := range []float64{p.Forward, p.Right, p.Up, p.Yaw} {
		if !(v >= -1 && v <= 1) || (!p.Hold && v != 0) {
			return false
		}
	}
	return true
}

// Safety interrupts pending exchanges before acquiring the transport lock.
// Both local latches survive transport failures and mission outcome resets.
func (c *Client) Safety(ctx context.Context, action string) (protocol.Receipt, error) {
	if action == "stop" {
		action = "pause"
	}
	if action != "pause" && action != "resume" && action != "estop" && action != "reset" && action != "disarm" {
		return protocol.Receipt{}, errors.New("invalid safety action")
	}
	return c.safety(ctx, action)
}

func (c *Client) safety(ctx context.Context, action string) (protocol.Receipt, error) {
	clearing := action == "reset" || action == "resume"
	c.controlMu.Lock()
	if action == "resume" && c.inhibited.Load() {
		c.controlMu.Unlock()
		return protocol.Receipt{}, errors.New("E-stop must be reset before resume")
	}
	var generation uint64
	if clearing {
		expected, ok := ctx.Value(manualGenerationKey{}).(uint64)
		if !ok || !c.generation.CompareAndSwap(expected, expected+1) {
			c.controlMu.Unlock()
			return protocol.Receipt{}, errors.New("fresh safety generation required")
		}
		generation = expected + 1
	} else {
		generation = c.generation.Add(1)
	}
	c.safetyPending.Add(1)
	if action == "estop" {
		c.inhibited.Store(true)
		c.paused.Store(true)
	}
	if action == "disarm" {
		c.disarmPending.Store(true)
	}
	if action == "pause" || action == "disarm" {
		c.paused.Store(true)
	}
	c.controlMu.Unlock()
	ctx = context.WithValue(ctx, exchangeGenerationKey{}, generation)
	defer c.safetyPending.Add(-1)
	c.socketMu.Lock()
	interrupt := c.conn
	c.socketMu.Unlock()
	if interrupt != nil {
		interrupt.SetReadDeadline(time.Now())
	}
	c.transportMu.Lock()
	defer c.transportMu.Unlock()
	c.mu.Lock()
	defer c.mu.Unlock()
	if generation != c.generation.Load() {
		return protocol.Receipt{}, ErrLink
	}
	c.autoEpoch = 0
	if action == "mode_manual" {
		c.modeRequested, c.modeStatus = "manual", "requested"
	} else {
		c.clearMode()
	}
	if action == "estop" {
		c.estopStatus = "requested"
	}
	if action == "pause" || action == "disarm" {
		c.pauseStatus = "requested"
	}
	c.record("safety_"+action, nil)
	fail := func() {
		if action == "estop" || action == "reset" {
			c.inhibited.Store(true)
			c.estopStatus = "unknown"
		}
		if action == "mode_manual" {
			c.modeRequested, c.modeStatus = "manual", "unknown"
		}
		if action == "pause" || action == "resume" || action == "disarm" {
			c.paused.Store(true)
			c.pauseStatus = "unknown"
		}
	}
	urgent := action == "estop" || action == "pause" || action == "mode_manual" || action == "disarm"
	if c.session == (protocol.SessionID{}) && urgent && c.waitInterface != "" {
		// A first Wi-Fi bind invalidates previous input but must keep this
		// stop request if it still owns the current generation.
		c.controlMu.Lock()
		if generation != c.generation.Load() {
			c.controlMu.Unlock()
			return protocol.Receipt{}, ErrLink
		}
		err := c.ensureInterface()
		generation = c.generation.Load()
		c.controlMu.Unlock()
		if err != nil {
			fail()
			return protocol.Receipt{}, err
		}
		ctx = context.WithValue(ctx, exchangeGenerationKey{}, generation)
	}
	if !urgent || c.session == (protocol.SessionID{}) || time.Since(c.replyAt) >= 1800*time.Millisecond {
		if err := c.connectOrPoll(ctx); err != nil {
			fail()
			return protocol.Receipt{}, err
		}
	}
	espEstopped := c.telemetry != nil && c.telemetry.ESPStatus != nil && c.telemetry.ESPStatus.EstopLatched
	if action == "resume" && (c.inhibited.Load() || espEstopped) {
		return protocol.Receipt{}, errors.New("E-stop must be reset before resume")
	}
	if action == "reset" && !c.inhibited.Load() && !espEstopped {
		return protocol.Receipt{}, ErrLink
	}
	if clearing && c.journal != nil && !c.journal.OK() {
		fail()
		return protocol.Receipt{}, errors.New("journal unavailable")
	}
	// Reassert a stronger request if it was interrupted before reaching the Pi.
	needPause := c.paused.Load() && (c.telemetry == nil || !c.telemetry.BenchPaused)
	if action == "reset" && needPause {
		if ack, err := c.safetyExchange(ctx, "pause"); err != nil || !ack.BenchPaused {
			fail()
			return protocol.Receipt{}, ErrLink
		}
		c.pauseStatus = "confirmed"
	}
	if action != "estop" && (urgent || (action == "reset" && !espEstopped)) &&
		c.inhibited.Load() && (c.telemetry == nil || !c.telemetry.BenchEstop) {
		if ack, err := c.safetyExchange(ctx, "estop"); err != nil || !ack.BenchEstop {
			c.estopStatus = "unknown"
			fail()
			return protocol.Receipt{}, ErrLink
		}
		c.estopStatus = "confirmed"
	}
	if action != "estop" && action != "disarm" && c.disarmPending.Load() {
		if ack, err := c.safetyExchange(ctx, "disarm"); err != nil || !ack.BenchPaused {
			fail()
			return protocol.Receipt{}, ErrLink
		}
		c.controlMu.Lock()
		if generation == c.generation.Load() {
			c.disarmPending.Store(false)
		}
		c.controlMu.Unlock()
		needPause = false
	}
	if action == "mode_manual" && needPause {
		if ack, err := c.safetyExchange(ctx, "pause"); err != nil || !ack.BenchPaused {
			fail()
			return protocol.Receipt{}, ErrLink
		}
	}
	receipt, err := c.safetyExchange(ctx, action)
	if err != nil {
		fail()
		return protocol.Receipt{}, err
	}
	c.controlMu.Lock()
	defer c.controlMu.Unlock()
	if generation != c.generation.Load() {
		return protocol.Receipt{}, ErrLink
	}
	if action == "disarm" && receipt.BenchPaused {
		c.disarmPending.Store(false)
	}
	if action == "mode_manual" {
		c.modeRequested, c.modeStatus = "manual", "confirmed"
		if receipt.Mode != "manual" || receipt.Status == protocol.StatusRejected {
			c.modeStatus = "unknown"
		}
	}
	if receipt.BenchEstop {
		c.inhibited.Store(true)
		c.estopStatus = "confirmed"
	} else if action == "reset" && receipt.Status == protocol.StatusQueued && generation == c.generation.Load() {
		c.inhibited.Store(false)
		c.estopStatus = "clear"
	} else if action == "estop" {
		c.estopStatus = "unknown"
	}
	if receipt.BenchPaused {
		c.paused.Store(true)
		c.pauseStatus = "confirmed"
	} else if action == "resume" && receipt.Status == protocol.StatusQueued && generation == c.generation.Load() {
		c.paused.Store(false)
		c.pauseStatus = "clear"
	} else if action == "pause" || action == "disarm" {
		c.pauseStatus = "unknown"
	}
	return receipt, nil
}

func (c *Client) safetyExchange(ctx context.Context, action string) (protocol.Receipt, error) {
	kind, ack := protocol.Safety, protocol.SafetyAck
	var payload any = protocol.SafetyPayload{Action: action, Epoch: c.epoch}
	if action == "mode_manual" {
		kind, ack = protocol.Mode, protocol.ModeAck
		payload = protocol.ModePayload{Mode: "manual", Epoch: c.epoch}
	}
	p, err := c.packet(kind, payload)
	if err != nil {
		return protocol.Receipt{}, err
	}
	r, _, received, err := c.exchange(ctx, p, ack, 200*time.Millisecond, true)
	if err != nil {
		c.expireSession()
		return protocol.Receipt{}, err
	}
	var receipt protocol.Receipt
	if protocol.DecodeJSON(r.Payload, &receipt) != nil {
		return protocol.Receipt{}, ErrLink
	}
	c.epoch, c.tick, c.replyAt = receipt.Epoch, r.TickMS, received
	c.record("safety_receipt", &receipt)
	return receipt, nil
}
