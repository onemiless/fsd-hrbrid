import unittest
from unittest import mock

from host import flash_panda as fp, panda_client as pc
from tests.test_host_tools import opener, sign_image


class TestBlackFlash(unittest.TestCase):
  def test_settings_sectors_never_erased(self):
    marker = b"fsd-hybrid-black-m3.4.8\0"
    maximum = 0x08020000 - fp.BOARDS[3]["base"]
    for size in (maximum - 4, maximum, maximum + 4):
      img = sign_image(fp.BOARDS[3]["base"], body_len=size - 144 - len(marker), marker=marker)
      board = pc.MockPanda(3)
      if size < maximum:
        fp.flash(img, opener(board), log=lambda _: None)
        self.assertEqual(board.erased, [1, 2, 3, 4])
      else:
        with self.assertRaisesRegex(fp.FlashError, "sectors 1..4"):
          fp.flash(img, opener(board))
        self.assertEqual(board.requests, [])

  def test_legacy_descriptor_and_reply(self):
    uid = "ab" * 12
    for bcd, magic, ok in [(0x300, fp.FLASHER_MAGIC, True), (0x600, fp.FLASHER_MAGIC, False),
                           (0x300, bytes(4), False)]:
      def init(t, vid, pids, serial):
        self.assertEqual((vid, pids, serial), (0xBBAA, (pc.BOOTSTUB_PID,), uid))
        t.h = 1
        t.lib = mock.Mock()
        t.lib.libusb_get_device_descriptor.side_effect = descriptor

      def descriptor(dev, buf):
        buf.raw = pc.USB_DEVICE_DESC.pack(18, 1, 0, 0, 0, 0, 64, 0xBBAA, 0xDDEE, bcd, 0, 0, 1, 1)
        return 0

      reply = b"\xff\x00\xc1\x3e" + magic + bytes(4)
      with mock.patch.object(pc.UsbInterface, "__init__", init), \
           mock.patch.object(pc.LibUsbTransport, "control_in", return_value=reply), \
           mock.patch.object(pc.UsbInterface, "close") as close:
        if ok:
          self.assertEqual(fp._read_hw(fp.LegacyBlackBootstub(uid)), b"\x03")
        else:
          with self.assertRaises(fp.FlashError):
            fp.LegacyBlackBootstub(uid)
          close.assert_called_once()

  def test_duplicate_uid_only_waits_during_pinned_reconnect(self):
    with mock.patch.object(fp.time, "sleep"):
      find = mock.Mock(side_effect=[pc.AmbiguousPanda(), "unique"])
      self.assertEqual(fp.wait_for(find, 1, "app", pinned=True), "unique")
      with self.assertRaises(pc.AmbiguousPanda):
        fp.wait_for(mock.Mock(side_effect=pc.AmbiguousPanda()), 1, "app")
