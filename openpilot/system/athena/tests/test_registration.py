import os
import re
import tempfile

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.athena.registration import register, UNREGISTERED_DONGLE_ID


class TestRegistration(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()
    self.params.remove("DongleId")

  def test_generates_random_dongle_id(self, mocker):
    with tempfile.TemporaryDirectory() as tmp:
      mocker.patch("openpilot.system.athena.registration.Paths.persist_root", return_value=tmp)
      first = register()
      assert re.fullmatch(r"[0-9a-f]{16}", first)
      assert first != UNREGISTERED_DONGLE_ID
      assert self.params.get("DongleId") == first
      # A second call must reuse the persisted random ID.
      assert register() == first

  def test_keeps_existing_dongle_id(self, mocker):
    with tempfile.TemporaryDirectory() as tmp:
      mocker.patch("openpilot.system.athena.registration.Paths.persist_root", return_value=tmp)
      self.params.put("DongleId", "0123456789abcdef", block=True)
      assert register() == "0123456789abcdef"
      assert self.params.get("DongleId") == "0123456789abcdef"

  def test_uses_persisted_dongle_id(self, mocker):
    with tempfile.TemporaryDirectory() as tmp:
      comma_dir = tmp + "/comma"
      os.mkdir(comma_dir)
      with open(comma_dir + "/dongle_id", "w") as file:
        file.write("fedcba9876543210")
      mocker.patch("openpilot.system.athena.registration.Paths.persist_root", return_value=tmp)
      assert register() == "fedcba9876543210"
      assert self.params.get("DongleId") == "fedcba9876543210"
