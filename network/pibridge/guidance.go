package pibridge

import (
	"encoding/json"
	"math"
	"time"

	"dtr.local/link/protocol"
)

const guidanceFreshnessMS = 450

// GuidanceSnapshot is local to the Pi. The display may preserve observations
// longer than the worker can use them for controller guidance.
type GuidanceSnapshot struct {
	Seq                    uint64
	Cmd, Phase, Label      string
	Fan, Follow            bool
	YawDeg, ElevM, TravelM *float64
	AgeMS, LostMS          *float64
	SearchDir              int
	Source                 string
	Ready                  bool
	FetchedAt              time.Time
	frameAgeMS             float64
}

type legacyGuidance struct {
	Version   int      `json:"v"`
	Seq       uint64   `json:"seq"`
	Cmd       string   `json:"cmd"`
	Phase     string   `json:"phase"`
	Fan       *bool    `json:"fan"`
	LostMS    *float64 `json:"lost_ms"`
	SearchDir int      `json:"search_dir"`
	Target    *struct {
		Label   string   `json:"label"`
		Follow  bool     `json:"follow"`
		YawDeg  *float64 `json:"yaw_deg"`
		ElevM   *float64 `json:"elev_m"`
		TravelM *float64 `json:"travel_m"`
		AgeMS   *float64 `json:"age_ms"`
	} `json:"target"`
}

var guidanceCommands = map[string]uint8{"SEARCH": 0, "TRACK": 1, "LOST": 2, "FAN_ON": 3, "ENTER": 4, "AVOID": 5}
var guidancePhases = map[string]uint8{"balloon": 0, "capture": 1, "goal": 2}
var guidanceLabels = map[string]uint8{
	"green_balloon": 0, "purple_balloon": 1, "orange_circle": 2, "orange_square": 3,
	"orange_triangle": 4, "yellow_circle": 5, "yellow_square": 6, "yellow_triangle": 7, "": 0xFF,
}

func sameNumber(a *float64, b any) bool {
	n := number(b)
	if a == nil {
		return b == nil
	}
	return n != nil && *a == *n
}

func parseGuidance(v protocol.Vision, outgoing, draft map[string]any, fetched time.Time) GuidanceSnapshot {
	var row legacyGuidance
	line := str(outgoing["legacy_jsonl"])
	if !v.Ready || line == nil || len(*line) > 8192 || json.Unmarshal([]byte(*line), &row) != nil ||
		row.Version != 1 || row.Seq == 0 || v.FrameSequence == nil || row.Seq != *v.FrameSequence ||
		v.Intent == nil || row.Cmd != *v.Intent || v.Fan == nil || row.Fan == nil || *row.Fan != *v.Fan ||
		row.SearchDir < -1 || row.SearchDir > 1 || (row.LostMS != nil && *row.LostMS < 0) {
		return GuidanceSnapshot{}
	}
	g := GuidanceSnapshot{
		Seq: row.Seq, Cmd: row.Cmd, Phase: row.Phase, Fan: *row.Fan, LostMS: row.LostMS,
		SearchDir: row.SearchDir, Source: v.Source, FetchedAt: fetched, frameAgeMS: *v.AgeMS,
	}
	if row.Target != nil {
		t := row.Target
		g.Label, g.Follow = t.Label, t.Follow
		g.YawDeg, g.ElevM, g.TravelM, g.AgeMS = t.YawDeg, t.ElevM, t.TravelM, t.AgeMS
		if g.Label == "" || (g.AgeMS != nil && *g.AgeMS < 0) {
			return GuidanceSnapshot{}
		}
	}
	vector := obj(draft["target_vector"])
	if !sameNumber(g.YawDeg, vector["yaw_deg"]) || !sameNumber(g.ElevM, vector["elev_m"]) ||
		!sameNumber(g.TravelM, vector["travel_m"]) {
		return GuidanceSnapshot{}
	}
	_, cmdOK := guidanceCommands[g.Cmd]
	_, phaseOK := guidancePhases[g.Phase]
	_, labelOK := guidanceLabels[g.Label]
	g.Ready = cmdOK && phaseOK && labelOK
	return g
}

func (s *Source) Guidance(now time.Time) GuidanceSnapshot {
	s.mu.RLock()
	g := s.guidance
	s.mu.RUnlock()
	g.Ready = g.fresh(now)
	return g
}

func (g GuidanceSnapshot) fresh(now time.Time) bool {
	elapsed := now.Sub(g.FetchedAt)
	return g.Ready && !g.FetchedAt.IsZero() && elapsed >= 0 &&
		g.frameAgeMS+float64(elapsed)/float64(time.Millisecond) < guidanceFreshnessMS
}

func (g GuidanceSnapshot) motorFrame(now time.Time, session uint32, seq uint16, epoch uint32) (E2, bool) {
	if g.Source != "camera" || !g.fresh(now) {
		return E2{}, false
	}
	e := E2{
		Session: session, Seq: seq, Source: 'V', Cmd: guidanceCommands[g.Cmd], Phase: guidancePhases[g.Phase],
		Label: guidanceLabels[g.Label], ControlEpochLow: uint8(epoch), YawCD: UnknownSigned,
		ElevCM: UnknownSigned, TravelCM: UnknownAge, AgeMS: UnknownAge, Lost100MS: UnknownLost,
	}
	if g.YawDeg != nil {
		value := math.Round(*g.YawDeg * 100)
		if value > UnknownSigned && value <= math.MaxInt16 {
			e.Flags |= E2YawValid
			e.YawCD = int16(value)
		}
	}
	if g.ElevM != nil {
		value := math.Round(*g.ElevM * 100)
		if value > UnknownSigned && value <= math.MaxInt16 {
			e.Flags |= E2ElevValid
			e.ElevCM = int16(value)
		}
	}
	if g.TravelM != nil {
		value := math.Round(*g.TravelM * 100)
		if value >= 0 && value < UnknownAge {
			e.Flags |= E2TravelValid
			e.TravelCM = uint16(value)
		}
	}
	if g.Fan {
		e.Flags |= E2FanRequested
	}
	if g.Follow && g.LostMS == nil {
		e.Flags |= E2FollowFresh
	}
	switch g.SearchDir {
	case 1:
		e.Flags |= E2SearchRight
	case -1:
		e.Flags |= E2SearchLeft
	}
	elapsedMS := float64(now.Sub(g.FetchedAt)) / float64(time.Millisecond)
	if g.AgeMS != nil {
		e.AgeMS = uint16(math.Min(UnknownAge-1, *g.AgeMS+elapsedMS))
	}
	if g.LostMS != nil {
		e.Lost100MS = uint8(math.Min(UnknownLost-1, (*g.LostMS+elapsedMS)/100))
	}
	return e, true
}
