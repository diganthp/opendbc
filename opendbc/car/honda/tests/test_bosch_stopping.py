import unittest
from types import SimpleNamespace

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, DBC

LongCtrlState = structs.CarControl.Actuators.LongControlState

NO_GAS = -30000
UPHILL = 0.05  # rad, about 5%


class BoschCar:
  """Runs the real car controller and reads back the gas and brake message it sends to the car"""

  def __init__(self, candidate=CAR.HONDA_ACCORD_11G):
    fingerprint = {bus: {} for bus in range(8)}
    CP = CarInterface.get_params(candidate, fingerprint, [], alpha_long=True, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, [], alpha_long=True, is_release_sp=False, docs=False)
    assert CP.openpilotLongitudinalControl
    self.CI = CarInterface(CP, CP_SP)
    for _ in range(4):  # fills in the car state the controller reads, long enough without the stock radar to have taken over
      self.CI.update([])
    self.CC_SP = structs.CarControlSP()
    self.bus = self.CI.CC.CAN.pt
    self.parser = CANParser(DBC[candidate][Bus.pt], [("ACC_CONTROL", 0)], self.bus)
    self.CI.CC.gasfactor = self.CI.CC.windfactor = 1.0  # ignore anything learned earlier
    self.nanos = 0

  def step(self, accel, state=LongCtrlState.pid, v_ego=0.0, a_ego=0.0, pitch=0.0, long_active=True, seconds=0.02):
    CC = structs.CarControl(enabled=True, longActive=long_active, orientationNED=[0.0, pitch, 0.0])
    CC.actuators = structs.CarControl.Actuators(accel=accel, longControlState=state if long_active else LongCtrlState.off)
    out = self.CI.CS.out
    out.vEgo, out.aEgo, out.standstill, out.gasPressed = v_ego, a_ego, v_ego < 1e-5, not long_active
    for _ in range(round(seconds / 0.01)):
      _, can_sends = self.CI.CC.update(CC.as_reader(), self.CC_SP, self.CI.CS, self.nanos)
      self.nanos += 10_000_000
      self.parser.update([(self.nanos, can_sends)])
    msg = self.parser.vl["ACC_CONTROL"]
    return SimpleNamespace(accel=msg["ACCEL_COMMAND"], gas=msg["GAS_COMMAND"], brake=bool(msg["BRAKE_REQUEST"]))


class TestBoschStopping(unittest.TestCase):
  def test_brakes_not_gas_while_stopping_uphill(self):
    car = BoschCar()
    for v_ego in (0.4, 0.2, 0.0):
      msg = car.step(-0.1, LongCtrlState.stopping, v_ego=v_ego, pitch=UPHILL)
      self.assertTrue(msg.brake, v_ego)
      self.assertEqual(msg.gas, NO_GAS, v_ego)

  def test_gentle_stop_uphill_never_asks_for_gas(self):
    for v_ego in (2.9, 1.5, 0.5):
      msg = BoschCar().step(-0.2, v_ego=v_ego, a_ego=-0.2, pitch=UPHILL)
      self.assertTrue(msg.brake, v_ego)
      self.assertEqual(msg.gas, NO_GAS, v_ego)

  def test_extra_brake_reaches_the_car_uphill(self):
    # asked to slow down, but the car isn't slowing
    car = BoschCar()
    msg = car.step(-0.3, v_ego=1.0, a_ego=0.0, pitch=UPHILL, seconds=2.0)
    self.assertLess(msg.accel, -0.3)
    self.assertTrue(msg.brake)

  def test_brakes_do_not_ease_off_when_speed_reads_zero(self):
    car = BoschCar()
    rolling = car.step(-0.3, LongCtrlState.stopping, v_ego=0.3, a_ego=0.0, seconds=2.0)
    self.assertLess(rolling.accel, -0.6)
    previous = rolling.accel
    for _ in range(200):
      msg = car.step(-0.3, LongCtrlState.stopping, v_ego=0.0)
      self.assertLessEqual(msg.accel, previous + 1e-6)
      self.assertTrue(msg.brake)
      previous = msg.accel

  def test_brakes_firm_up_once_stopped(self):
    car = BoschCar()
    just_stopped = car.step(-0.1, LongCtrlState.stopping, seconds=0.4)
    self.assertAlmostEqual(just_stopped.accel, -0.1, places=2)
    held = car.step(-0.1, LongCtrlState.stopping, seconds=3.0)
    self.assertAlmostEqual(held.accel, car.CI.CP.stopAccel, places=2)

  def test_pulls_away_as_soon_as_told_to(self):
    car = BoschCar()
    car.step(-0.1, LongCtrlState.stopping, seconds=5.0)
    msg = car.step(0.8)
    self.assertFalse(msg.brake)
    self.assertAlmostEqual(msg.accel, 0.8, places=2)
    self.assertGreater(car.step(0.8, seconds=0.2).gas, 100)

  def test_no_brake_dump_after_creeping_up_on_the_gas(self):
    car = BoschCar()
    car.step(0.0, v_ego=1.5, a_ego=0.9, long_active=False, seconds=3.0)
    self.assertGreater(car.step(-0.8, v_ego=2.5, a_ego=0.5, seconds=0.3).accel, -1.3)

  def test_driver_gas_releases_brakes(self):
    car = BoschCar()
    car.step(-0.1, LongCtrlState.stopping, seconds=5.0)
    msg = car.step(0.0, v_ego=0.5, a_ego=1.0, long_active=False)
    self.assertFalse(msg.brake)
    self.assertEqual((msg.accel, msg.gas), (0.0, NO_GAS))
    # and nothing is left over once the driver lets go
    self.assertAlmostEqual(car.step(-0.2, v_ego=5.0, a_ego=-0.2).accel, -0.2, places=2)


if __name__ == "__main__":
  unittest.main()
