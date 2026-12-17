# Limelight camera snapshot

Captured 2026-11-16 00:28 UTC (2026-11-15 evening US Eastern) from the directly
connected camera. Active slot was **8**, Python SnapScript, firmware **Limelight
3A 2025.1**. These are exports, not changes applied to the camera. No pipeline
switch, script upload, settings update, robot command, or Git commit was made.

Files:

- `snapscript.py`: exact source returned to the camera dashboard's Monaco editor
  for active pipeline 8, including the camera's `DETECTOR_SCALE = 1.0` edit.
  The existing development file `../../hive_snapscript.py` is preserved separately.
- `snapscript-settings.json`: literal top-level constants extracted from that
  source for convenient review. Matrices and computed constants remain in the source.
- `pipeline-8.vpr`: saved-on-camera pipeline 8 JSON fetched through
  `/pipeline-atindex?index=8`; suitable as a pipeline settings export.
- `pipeline-8.dashboard.json`: pipeline settings held by the dashboard at capture.
- `dashboard-vs-saved.json`: differences between the dashboard and saved export.
- `pipeline-9.vpr`: saved-on-camera settings for the earlier slot 9. This snapshot
  does not include a separate retrieval of slot 9's Python source.
- `hardware-report.json`: calibration/intrinsics reported by the camera.
- `fieldmap.fmap`: field map loaded by the dashboard; retained for completeness.
  The custom SnapScript uses its embedded HIVE model, not this native field map.
- `status.json`, `capture.json`: device status and dashboard capture provenance.
- `SHA256SUMS`: hashes of the exported files.

The saved pipeline 8 uses resolution enum 3 (dashboard label: 1280x960 40fps),
normal stream orientation, exposure 1224 in 0.01 ms units (12.24 ms), gain 20.2,
black level 0, no flicker correction, red balance 1280, and blue balance 1500.
The dashboard capture instead held exposure 2454 and gain 19.9. Both versions are
preserved; no attempt was made to reconcile them or flush settings to disk.

The script uses 82.55 mm tags and detector scale 1.0. Its nearby comment still
says half resolution; the numeric value is preserved exactly from the camera.
Pipeline 8's native AprilTag size/3D settings are retained verbatim in its export;
the Python script supplies its own size and PnP implementation.

For restoring settings manually, import the desired `.vpr` and paste the complete
`snapscript.py` into that pipeline's Python editor. Use
`pipeline-8.dashboard.json` instead if deliberately restoring the dashboard-held
values. Review the target slot first; no automatic restore is performed here.
