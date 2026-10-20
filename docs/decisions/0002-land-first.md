# 0002 — Land on the target first, release payload later

**Date:** 2026-10-20 · **Status:** accepted

## Context
The proposal's deliverable is payload release over a target. On the Tello there is no payload capacity
and no way to drive a servo, and the platform decision is still open (see 0001).

## Decision
Phase 1 goal is autonomous **landing** on the target: same perception, estimation and visual servoing,
with a controlled descent and hand-over to autoland. Payload release becomes phase 2 and is kept as a
switchable mode (`delivery_mode: release`) so nothing is thrown away.

## Consequences
- The 20 cm success metric applies to the drone's touchdown point.
- Release mechanism design (0003) is unblocked from the schedule's critical path.
- The descent phase must handle the target leaving the camera view; the filter carries the estimate.
