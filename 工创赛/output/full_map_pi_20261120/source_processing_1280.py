"""Smaller source CV input; camera mode and calibration coordinates stay intact.

Rim:1920x1080 -> 1280x720 -> letterbox1280x960, mapped back to calibration.
Materials: keep the validated native input and use the detector's internal
ROI scaling at two thirds of its existing scale. No validation is bypassed.
"""
from copy import deepcopy
from dataclasses import replace
import cv2
import numpy as np

SCALE=2.0/3.0
OFFSET=np.array([0.0,120.0])


def to_small(points):
    return (np.asarray(points,dtype=float)+.5)*SCALE-.5+OFFSET


def to_calibrated(points):
    return (np.asarray(points,dtype=float)+.5-OFFSET)/SCALE-.5


def small_config(config):
    c=deepcopy(config)
    if (c['image_width'],c['image_height'])!=(1920,1080):
        raise ValueError('Source processing expects the existing1920x1080 calibration')
    c['image_width'],c['image_height']=1280,960
    for box in c['regions'].values():
        # Preserve rectangle edges; centers map with OpenCV half-pixel geometry.
        for k,offset in (('x',0),('y',120)):
            box[k]=round(box[k]*SCALE+offset)
        for k in ('width','height'):box[k]=round(box[k]*SCALE)
    for k in ('minimum_area_px','maximum_area_px'):c['detection'][k]*=SCALE*SCALE
    for k in ('minimum_dimension_px','maximum_dimension_px',
              'slot_interior_margin_px','maximum_match_distance_px'):
        c['detection'][k]*=SCALE
    for k in ('open_kernel_px','close_kernel_px'):
        c['detection'][k]=max(1,round(c['detection'][k]*SCALE))
    for k in ('moving_speed_px_s','near_stop_speed_px_s'):c['motion'][k]*=SCALE
    return c


class SourceProcessing:
    def __init__(self):
        self.original=None
        self.detector=None

    def frame(self,frame):
        if frame.shape!=(1080,1920,3):
            raise ValueError('Keep calibrated camera mode1920x1080; do not stretch a native4:3 mode')
        image=np.zeros((960,1280,3),dtype=frame.dtype)
        image[120:840]=cv2.resize(frame,(1280,720),interpolation=cv2.INTER_AREA)
        return image

    def detect(self,original,image,timestamp):
        if image.shape!=(1080,1920,3):
            raise ValueError('Material detector keeps its validated1920x1080 input')
        if original is not self.original:
            from material_pickup_detector import MaterialPickupDetector
            self.original=original
            config=deepcopy(original.config)
            config['detection']['processing_scale']*=SCALE
            self.detector=MaterialPickupDetector(config,original.color_config)
        return self.detector.detect(image,timestamp=timestamp)


class SourceRim1280:
    def __init__(self,profile,path):
        from adaptive_source_rim_20261115 import AdaptiveSourceRim
        from turntable_detector import TurntableDetector
        self.original=AdaptiveSourceRim(profile,path)
        self.profile=profile
        c=self.original.detector.config
        lengths=('minimum_radius_px','maximum_radius_px','minimum_center_distance_px',
                 'radial_search_half_width_px','maximum_fit_rms_px',
                 'local_recheck_rms_above_px','reacquisition_jump_px',
                 'maximum_center_jitter_px','maximum_radius_jitter_px')
        self.detector=TurntableDetector(replace(c,**{k:getattr(c,k)*SCALE for k in lengths}))

    def reset(self):
        self.detector.reset()

    def estimate(self,image):
        if image.shape!=(960,1280,3):raise ValueError('Expected1280x960 source processing canvas')
        value=self.detector.detect(image)
        if not value.detected or not value.stable or not self.detector.samples:
            raise ValueError(value.detail)
        raw_rms=self.detector.samples[-1].fit_rms_px
        # Public calibration uses MATLAB1-based pixels.
        center=to_calibrated([value.center_x_px,value.center_y_px])+1
        delta=center-np.asarray(self.profile['reference_center_px'],dtype=float)
        correction=np.linalg.solve(np.asarray(self.profile['response_px_per_command_mm']),-delta)
        error=delta*float(self.profile['scale_mm_per_px']);norm=float(np.linalg.norm(error))
        return dict(center_px=center.tolist(),radius_px=value.radius_px/SCALE,
            fit_rms_px=max(raw_rms,value.fit_rms_px)/SCALE,
            raw_fit_rms_px=raw_rms/SCALE,median_fit_rms_px=value.fit_rms_px/SCALE,
            delta_px=delta.tolist(),error_mm=error.tolist(),
            error_norm_mm=norm,right_forward_mm=correction.tolist(),
            within_tolerance=norm<=self.profile['position_tolerance_mm'],motion_allowed=False,
            source='existing_rim_1280_letterbox',profile_id=self.profile['profile_id'],
            detector_config=str(self.original.config_path),
            detector_config_sha256=self.original.config_sha256,tracking_mode=value.tracking_mode,
            stable=True,raw_current_frame=False,temporal_filter_used=True,processing_size=[1280,960],
            calibrated_coordinate_size=[1920,1080])
