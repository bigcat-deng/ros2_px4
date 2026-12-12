# Final QR hover (post-route)

On **self-check**, C randomly picks one sticker from `p2b_qr/config/known_targets.yaml`
and publishes it as `final_target` on `/uc10/state` (and in the SELF_CHECK / START JSON).

Sitrep shows a banner **above the map** and a yellow crosshair at the preset pose.

After coverage wp_id 1–25, `uc10_fly_b` flies to that XY at cruise altitude, settles,
emits `WP_REACHED` with `last_coverage=true` (triggers uc08 fuse / P3 map handoff), then
hovers there. UGV release path is unchanged.

UGV side intentionally not modified in this change.
