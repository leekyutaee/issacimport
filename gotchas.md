# Gotchas

## VHACD pipeline verification

- Active collision prim path is always `/<link>/vhacd_collision/part_XXX`.
  If you see `collision_v2`, `manual_collision`, or `colliders/` enabled, an
  old USD pre-refactor is being loaded — regenerate by re-running Step 2.
- The legacy STL single-mesh path and the `pipeline_step2_isaacsim_physics_ready_vhacd.py`
  monkeypatch wrapper were removed in the refactor. The base file
  (`pipeline_step2_isaacsim_physics_ready.py`) is now the only Step 2 entry point.

## Output directory layout

- All steps default output to `<repo>/<object_name>/`. The old `_vhacd` suffix
  is gone. If you have stale `*_vhacd/` directories from before the refactor,
  delete them or pass `--output_dir` explicitly to keep using them.

## Step 4 sizing

- Prefer `--object_size_cm <N>` over `--object_scale`. The two are mutually
  exclusive. The cm value is interpreted as the longest bbox axis; the chosen
  axis (X/Y/Z) is printed at spawn time so you can sanity-check alignment.
