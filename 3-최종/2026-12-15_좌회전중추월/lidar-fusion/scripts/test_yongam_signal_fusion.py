from collections import deque
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import carla
from yongam_deck_parking import DeckParking, BAYS
from yongam_signal_fusion import MarketApproach, SignalReader, read_lamps


class SignalTest(unittest.TestCase):
    def test_colors(self):
        for color, idx, rgb in [('red',0,(254,156,120)), ('green',2,(112,165,100)),
                                ('yellow',1,(200,190,60)), ('unknown',2,(255,255,255))]:
            pixels = bytearray(320*240*4)
            for v in range(120+(idx-1)*7-2,120+(idx-1)*7+3):
                for u in range(156,165):
                    i = (v*320+u)*4
                    pixels[i:i+3] = bytes(reversed(rgb))
            image = SimpleNamespace(width=320,height=240,transform=carla.Transform(),raw_data=pixels)
            self.assertEqual(read_lamps(image,(9.68,0,0,150))[0],color)

    @patch('yongam_signal_fusion.panel_center',return_value=(9.,0.,0.,90))
    @patch('yongam_signal_fusion.read_lamps',return_value=('green',[]))
    def test_sync(self, lamps, panel):
        r = SignalReader.__new__(SignalReader)
        r.images, r.scans = deque(), deque()
        r.events, r.evidence, r.last_frame, r.last_time = {}, {}, -1, -1.
        r.stop = None
        for i in (2,4,6):
            r.images.append(SimpleNamespace(frame=i))
            self.assertFalse(r.update(i,.05,i*.05))
            r.scans.append(SimpleNamespace(frame=i))
            self.assertEqual(r.update(i,.05,i*.05),i==6)
            self.assertEqual(r.update(i,.05,i*.05),i==6)
        self.assertFalse(r.update(15,.05,.75))

    def test_close_range_requires_confirmed_green(self):
        approach = MarketApproach(None, [], None, None, None, stop_margin_m=7.4)
        approach.reader = Mock()
        approach.reader.update.side_effect = [False, True]
        self.assertEqual(approach.limit(0., 1, .05, 2.4, 1., 4.), 0.)
        self.assertFalse(approach.committed)
        self.assertEqual(approach.limit(.05, 2, .05, 2.3, 1., 4.), 4.)
        self.assertTrue(approach.committed)
        self.assertEqual(approach.limit(.10, 3, .05, .5, 2., 4.), 4.)
        self.assertEqual(approach.limit(.15, 4, .05, -.1, 2., 4.), 4.)
        self.assertTrue(approach.passed)
        approach.reader.close.assert_called_once()

    def test_bay_needs_floor_and_clearance(self):
        p = DeckParking.__new__(DeckParking)
        b = BAYS[0]
        p.hits, p.scans, p.seen = {b:0}, {b:3}, {b:set()}
        self.assertFalse(p.clear(b))
        p.seen[b] = set(range(9))
        self.assertTrue(p.clear(b))
        p.hits[b] = 4
        self.assertFalse(p.clear(b))
