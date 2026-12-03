# Development History

Earlier iterations and fault-fix evidence, kept to show how the final system was reached.

| File | What it is |
|---|---|
| `autonomous_controller_v2.py` | Trajectory controller after the altitude sign-convention fix (Fault 1) |
| `verify_altitude_fix.py` + `flight_log_altitude_fix.csv` | Checks that the vertical channel is fixed **and** that horizontal tracking did not regress |
| `pn_layer1_analysis.py` · `pn_layer1_terminal_results.txt` | First PN run analysis and verified terminal results |
| `visual_pursuit_v1.py` → `visual_pursuit_v2.py` | Vision-pursuit iterations. v2 adds separate MAVSDK gRPC ports (Fault 2), the confirmed camera topic, and detection debounce with a brief lost-target hold. The arming-order fix (Fault 3) is in the final Stage 4 controller |

```bash
python verify_altitude_fix.py flight_log_altitude_fix.csv
```
