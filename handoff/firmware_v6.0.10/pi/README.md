# V6.0.10 Orange Pi candidate

This package is a local deployment candidate based on the deployed V6.0.9 1280×960 source adapter. It uses the existing detector's five-frame median center and requires its stable flag. The observation RMS remains the larger of the raw-frame and median-window RMS, so the existing 5.0 px acceptance limit still applies. A new MCU run/pose key resets the rim detector before collecting a new window.

The package does not alter the detector calibration or its 6.6 px internal maximum-fit parameter. Deployment and post-fix field behavior have not been verified.

The deployed 1280×960 adapter regression covers five-frame warm-up, median-center selection, raw RMS rejection against the retained 5.0 px acceptance limit, and existing full-map entry behavior.

`manifest.json` records the before/after SHA-256 values for both changed runtime files. `source_processing_1280-base.py` preserves the deployed V6.0.9 adapter. `adaptive_source_rim_20261115.py` is the parallel 1920-pixel adapter used by local full-map mode.
