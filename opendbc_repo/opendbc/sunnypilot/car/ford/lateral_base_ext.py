"""
BluePilot Ford lateral control infrastructure (angle-primary, adapted for 3xl).
"""

from collections import namedtuple
import openpilot.cereal.messaging as messaging
from opendbc.car.vehicle_model import VehicleModel

LateralResult = namedtuple('LateralResult', [
  'apply_curvature',
  'curvature_rate',
  'path_offset',
  'path_angle',
  'ramp_type',
  'precision_type',
  'lateralUncertainty',
])


class LateralBaseExt:
  def __init__(self, CP, CP_SP):
    self.sm = messaging.SubMaster(['modelV2', 'vehicleParameters', 'selfdriveState', 'radarState', 'lateralDelay', 'modelDataV2SP'])
    self.VM = VehicleModel(CP)
    self.model = None
    self.lp = None
    self.ss = None

    self.precision_type = 1
    self.lateralUncertainty = 0.0
    self.bp_curvature_deviation_limited = False
    self.lane_change = False
    self.path_angle_last = 0.0
    self.lane_change_factor_bp = [4.4, 40.23]
    self.lane_change_factor_low = 0.95

    self.blendful_curvature = 0.0
    self.blendful_trust = 0.0
    self.blendful_enabled = False

  def get_current_curvature(self, CS):
    return -CS.out.yawRate / max(CS.out.vEgoRaw, 0.1)

  def update_sm(self):
    self.sm.update(0)

    if self.sm.updated['modelV2']:
      self.model = self.sm['modelV2']
    if self.sm.updated['vehicleParameters']:
      self.lp = self.sm['vehicleParameters']
    if self.sm.updated['selfdriveState']:
      self.ss = self.sm['selfdriveState']

    if self.sm.valid['modelDataV2SP']:
      self.blendful_curvature = float(self.sm['modelDataV2SP'].blendfulCurvature)
      self.blendful_trust = float(self.sm['modelDataV2SP'].blendfulTrust)

    if self.lp is not None:
      x = max(self.lp.stiffnessFactor, 0.1)
      sr = max(self.lp.steerRatio, 0.1)
      self.VM.update_params(x, sr)
