# Final QR hover (post-route)

## Semantics
1. **Self-check** locks only the **content identity** (which sticker is this mission’s final target).
2. After coverage wp 1–13 (3-2-3-2-3 hover), the UAV flies to that sticker’s **search-time detected map pose** from `/uc07` (`qr_center_project`), **not** `known_targets` priors.
3. Near that approximate pose it **ALIGN**s (chase latest detect + optional optical center), then dwells with `last_coverage=true` (uc08 fuse) and hovers.

If the locked content was never detected during cruise, fly_b **does not** fall back to the prior; it hovers at the last coverage WP and logs an error.

## Display
Sitrep banner above the map shows locked content; XY shows检出 pose when available.
