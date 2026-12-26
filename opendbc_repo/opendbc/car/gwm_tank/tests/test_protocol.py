import json
import random
import unittest
from unittest.mock import patch

from opendbc.car import structs
from opendbc.car.gwm_tank.interface import CarInterface
from opendbc.car.gwm_tank.protocol import ProtocolRecorder, TemplateFreshness, fresh_template, raptor_neutral_torque
from opendbc.car.gwm_tank.tests.test_gwm import fresh_inputs
from opendbc.car.gwm_tank.values import CAR, CarControllerParams
from opendbc.car.lateral import apply_driver_steer_torque_limits


class TestProtocol(unittest.TestCase):
  def interface(self, model=CAR.GWM_HAVAL_RAPTOR_23_24):
    cp=CarInterface.get_params(model,{},[],True,False,False)
    ci=CarInterface(cp,CarInterface.get_params_sp(cp,model,{},[],True,False,False))
    ci.update([]);fresh_inputs(ci)
    return ci

  def command(self):
    cc=structs.CarControl(enabled=True,latActive=True,longActive=True)
    cc.actuators.accel=.2;cc.actuators.torque=1/253
    return cc

  def test_neutral_mapping_never_exceeds_original_driver_or_rate_limits(self):
    params=CarControllerParams(structs.CarParams(carFingerprint=CAR.GWM_HAVAL_RAPTOR_23_24))
    rng=random.Random(3292)
    for _ in range(15000):
      prev=rng.randint(-253,253);requested=rng.randint(-253,253);driver=rng.uniform(-250,250)
      old=apply_driver_steer_torque_limits(requested,prev,driver,params)
      new=raptor_neutral_torque(old,prev,params)
      self.assertLessEqual(abs(new),abs(old))
      # Feeding the selected output into the original limiter must be stable.
      self.assertEqual(new,apply_driver_steer_torque_limits(new,prev,driver,params))
      if old!=1:self.assertEqual(old,new)
    self.assertEqual(raptor_neutral_torque(1,7,params),1)
    self.assertEqual(raptor_neutral_torque(1,1,params),0)

  def test_raptor_active_raw_zero_cannot_remain_for_four_frames(self):
    ci=self.interface();cc=self.command();ci.CC.apply_torque_last=7
    torques=[]
    for n in range(12):
      out,frames=ci.apply(cc,structs.CarControlSP(),n*10_000_000)
      if n%2==0:
        self.assertEqual([a for a,_,_ in frames],[0x143,0x12B])
        torques.append(out.torqueOutputCan)
    self.assertEqual(torques,[1,0,0,0,0,0])

  def test_tank_torque_code_is_unchanged(self):
    ci=self.interface(CAR.GWM_TANK_500);out,_=ci.apply(self.command(),structs.CarControlSP(),1)
    self.assertEqual(out.torqueOutputCan,1)

  def test_latest_permanent_fault_overrides_old_carcontrol(self):
    ci=self.interface();cc=self.command();ci.CC.steer_was_active=True;ci.CC.long_was_active=True
    ci.CS.out.steerFaultPermanent=True
    out,frames=ci.apply(cc,structs.CarControlSP(),1)
    self.assertNotIn(0x143,[a for a,_,_ in frames])
    steer=[d for a,d,_ in frames if a==0x12B]
    self.assertEqual(len(steer),1);self.assertFalse(steer[0][15]&32)
    self.assertEqual(out.torqueOutputCan,0)

  def test_temporary_fault_inhibits_steering_without_new_control_message(self):
    ci=self.interface();ci.CS.out.steerFaultTemporary=True
    out,frames=ci.apply(self.command(),structs.CarControlSP(),1)
    self.assertEqual([a for a,_,_ in frames],[0x143]);self.assertEqual(out.torqueOutputCan,0)

  def test_invalid_can_and_brake_do_not_actuate(self):
    for name in ('invalid','brake'):
      ci=self.interface()
      if name=='invalid':ci.CS.out.canValid=False
      else:ci.CS.out.brakePressed=True
      _,frames=ci.apply(self.command(),structs.CarControlSP(),1)
      self.assertEqual(frames,[])

  def test_factory_acc_exit_does_not_disable_host_outputs(self):
    ci=self.interface();cc=self.command()
    for n,on in enumerate((True,False,False)):
      ci.CS.out.cruiseState.enabled=on;ci.CC.frame=n*2
      _,frames=ci.apply(cc,structs.CarControlSP(),n*20_000_000)
      self.assertEqual([a for a,_,_ in frames],[0x143,0x12B])
      self.assertTrue(next(d for a,d,_ in frames if a==0x12B)[15]&32)
      self.assertTrue(cc.enabled)

  def test_stale_acc_template_stops_longitudinal_only(self):
    ci=self.interface();ci.CS.can_input_timestamp=200_000_001
    ci.CS.steer_stock_timestamp=ci.CS.eps_stock_timestamp=200_000_001
    _,frames=ci.apply(self.command(),structs.CarControlSP(),1)
    self.assertEqual([a for a,_,_ in frames],[0x12B])

  def test_frozen_timestamps_expire_without_any_other_can(self):
    guard=TemplateFreshness()
    self.assertTrue(guard.update(bytes(64),5_000_000_001,5_000_000_001,100))
    self.assertTrue(guard.update(bytes(64),5_000_000_001,5_000_000_001,100_000_100))
    self.assertFalse(guard.update(bytes(64),5_000_000_001,5_000_000_001,100_000_101))
    self.assertTrue(guard.update(bytes(64),5_020_000_001,5_020_000_001,100_000_102))

  def test_different_boot_and_monotonic_clock_origins(self):
    guard=TemplateFreshness()
    self.assertTrue(guard.update(bytes(64),90_000_000_000,90_000_000_000,1_000_000_000))
    self.assertFalse(guard.update(bytes(64),90_000_000_000,90_100_000_001,1_020_000_000))
    self.assertFalse(guard.update(bytes(64),89_000_000_000,90_100_000_001,1_020_000_001))

  def test_missing_malformed_and_future_templates_are_not_fresh(self):
    for data,stamp,now in ((None,1,1),(bytes(63),1,1),(bytes(64),0,1),(bytes(64),2,1)):
      self.assertFalse(fresh_template(data,stamp,now))

  def test_rejected_crc_never_refreshes_template_timestamp(self):
    ci=self.interface();packer=ci.CC.packer
    original=packer.make_can_msg(0x143,2,{'COUNTER_BRAKE':0})
    ci.update([(1,[original])]);saved=ci.CS.acc_stock_data
    damaged=bytearray(original[1]);damaged[13]^=1
    ci.update([(200_000_001,[(0x143,bytes(damaged),2)])])
    self.assertEqual(ci.CS.acc_stock_timestamp,1);self.assertEqual(ci.CS.acc_stock_data,saved)
    self.assertFalse(fresh_template(saved,ci.CS.acc_stock_timestamp,ci.CS.can_input_timestamp))

  def test_recorder_is_bounded_and_has_pre_post_context(self):
    recorder=ProtocolRecorder();records=[]
    with patch('opendbc.car.gwm_tank.protocol.carlog.warning',side_effect=records.append):
      for i in range(300):
        recorder.update(dict(mono_ns=i*20_000_000,host_enabled=True,
                             eps_fault=i==150,factory_acc=True,input_inhibited=False))
    self.assertEqual(len(recorder.history),100);self.assertEqual(len(records),2)
    before,after=[json.loads(r.split(' ',1)[1]) for r in records]
    self.assertEqual(before['phase'],'before');self.assertEqual(len(before['samples']),101)
    self.assertEqual(after['phase'],'after');self.assertEqual(len(after['samples']),51)
    self.assertIsNone(recorder.pending)
