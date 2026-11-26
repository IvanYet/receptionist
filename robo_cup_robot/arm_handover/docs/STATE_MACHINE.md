# One-shot autonomous startup & receptionist pointing state machine

```mermaid
flowchart TD
 A[Start; read J and control source] --> B{Fresh safety; base stopped; empty gripper; Serial authority?}
 B -->|J0| X[X auto; verify I stopped plus fresh J0]
 X --> H[H auto; verify HOMING to J2]
 B -->|J2| W[WAIT_SEAT]
 B -->|Initial J3 before H / A| R[ONE automatic R; budget consumed]
 R -->|I fault cleared plus fresh J0| X
 R -->|timeout or new fault| F[FAILED; no further reset]
 H -->|J2| W
 H -->|J3/F| F
 W -->|Fresh seat-facing; base stationary| P[7 A commands sequentially; J2 check]
 P -->|All reached| D[DONE; publish pointing_done]
 P -->|J3/F or stale safety| F
```

Continuous J3 telemetry during the first J3 incident is not a separate fault. A second fault episode after successful initial reset is terminal; never auto R twice. These state transitions are conditional on healthy external supervision and physical commissioning.
