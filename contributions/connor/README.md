# Connor's original lost-target implementation

**Author: Connor.** Connor authored the supplied `lost_procedure.py`.
[The original file](lost_procedure.py) is preserved here
byte-for-byte, including its comments, constants, function and executable example.

| Provenance | Value |
| --- | --- |
| Submitted filename | `lost_procedure.py` |
| Received | 2026-11-09 |
| Original bytes | 781 |
| SHA-256 | `d3118c6aa358ce18146ab40ffe8075f4ddd522f851a079c42cc290d6b86ff441` |
| Runtime activation | None; preserved reference contribution |

## What Connor implemented

```python
def lost_procedure():
    return SEARCH_YAW_DEG, SEARCH_ELEV_M, SEARCH_TRAVEL_M
```

The defaults return **(-120.0 degrees, 0.0 metres, 0.0 metres)**: relative left
yaw, no requested elevation change, no requested forward travel. The tuple's
order and units match the target-vector interface described in his file.

His docstring describes the intended sequence, "turn 120 degrees left in place,
no climb, no travel, then look again." The function implements the vector return;
turn execution, completion, observation timing and target reacquisition require
surrounding integration.

## Separate project work

The current repository's LOST/SEARCH timing, existing tracking/mission logic,
Pause/E-stop controls, and the proposed search coordinator are separate work.
They are not attributed to this original submission. No changes to those runtime
paths are made by preserving this file.

The local archived lost-search readiness notes (outside Git) explicitly separate
Connor's implementation, existing project behaviour and separate runtime additions.
Future adaptations should live in a separately named module and cite
this original. Keep this file unchanged so reviews can identify exactly what
Connor supplied.
