package laptop

import (
	"bufio"
	"dtr.local/link/protocol"
	"encoding/json"
	"errors"
	"os"
	"sync"
	"sync/atomic"
	"time"
)

type journalRecord struct {
	Time    time.Time         `json:"time"`
	Event   string            `json:"event"`
	Receipt *protocol.Receipt `json:"receipt,omitempty"`
}

type Journal struct {
	f      *os.File
	q      chan journalRecord
	ok     atomic.Bool
	mu     sync.Mutex
	closed bool
	done   chan struct{}
}

func NewJournal(path string) (*Journal, error) {
	f, e := os.OpenFile(path, os.O_CREATE|os.O_EXCL|os.O_WRONLY, 0600)
	if e != nil {
		return nil, e
	}
	j := &Journal{f: f, q: make(chan journalRecord, 512), done: make(chan struct{})}
	j.ok.Store(true)
	go func() {
		defer close(j.done)
		bw := bufio.NewWriterSize(f, 16*1024)
		enc := json.NewEncoder(bw)
		flushTicker := time.NewTicker(time.Second)
		defer flushTicker.Stop()
		for {
			select {
			case x, ok := <-j.q:
				if !ok {
					if bw.Flush() != nil {
						j.ok.Store(false)
					}
					if f.Sync() != nil {
						j.ok.Store(false)
					}
					if f.Close() != nil {
						j.ok.Store(false)
					}
					return
				}
				if enc.Encode(x) != nil {
					j.ok.Store(false)
				} else if len(j.q) == 0 || x.Event == "safety_receipt" || x.Event == "mission_unknown" {
					if bw.Flush() != nil {
						j.ok.Store(false)
					}
				}
			case <-flushTicker.C:
				if bw.Buffered() > 0 && bw.Flush() != nil {
					j.ok.Store(false)
				}
			}
		}
	}()
	return j, nil
}
func (j *Journal) OK() bool { return j.ok.Load() }
func (j *Journal) Record(event string, r *protocol.Receipt) {
	j.mu.Lock()
	defer j.mu.Unlock()
	if j.closed {
		return
	}
	select {
	case j.q <- journalRecord{Time: time.Now().UTC(), Event: event, Receipt: r}:
	default:
		j.ok.Store(false)
	}
}
func (j *Journal) Close() error {
	j.mu.Lock()
	if !j.closed {
		j.closed = true
		close(j.q)
	}
	j.mu.Unlock()
	<-j.done
	if !j.OK() {
		return errors.New("laptop journal writer failed")
	}
	return nil
}
