# WAM-1 pipeline (portable)
Needs Python 3 + `pip install numpy scipy trimesh manifold3d shapely matplotlib pillow scikit-image networkx`.
Keep this folder at `WAM-1/pipeline` (inputs from `WAM-1/parts/print`). Paths are set in `wamcfg.py` (override with env WAM_ROOT).
- `python hubm.py` -> hub_canon_UR.stl (needed by play/sec scripts)
- `python build_v34.py UR|UL|LL|LR` -> v34/WAM1_FinBody_*, WAM1_Flap_*, WAM1_FinFlap_*_inplace (final fin)
- `python fitcheck34.py` -> overlap/gap check of all 4 fins vs hub
- `python rd_stand_build5.py` -> rd/RD_Industries_Desk_Stand_v5.stl
Not re-runnable: `build_ext24.py` (needs original v2 fin STLs + win_pts.py from the old machine); its outputs fixed_*_ext24_man.npz and flap_*_ext24.stl are already in this folder, so v31-v34 don't need it.
