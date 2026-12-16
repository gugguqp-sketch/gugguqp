import unittest
from yongam_deck_parking import edge_margins


class Margins(unittest.TestCase):
    def test_edges(self):
        for v,u,key in [(-1.38,6,'low_s'),(1.38,6,'high_s'),(0,3.47,'aisle'),(0,8.41,'back')]:
            corners=[(60+v,u),(60,5)]
            edges=edge_margins(corners,60)
            self.assertEqual(min(edges,key=edges.get),key)
            self.assertAlmostEqual(edges[key],-.01)
            self.assertAlmostEqual(min(edges.values()),min(min(1.37-abs(x-60),y-3.48,8.4-y)
                                                         for x,y in corners))
