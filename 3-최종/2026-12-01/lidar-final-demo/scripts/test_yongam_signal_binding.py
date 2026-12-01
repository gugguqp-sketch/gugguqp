"""지도 위치 대응이 모호하거나 멀면 신호를 임의로 선택하지 않는지 검사."""
import unittest
from types import SimpleNamespace
import carla
from yongam_t_signal import bind_lights

class Actor:
    def __init__(self,number,sid,x):self.id=number;self.sid=sid;self.pos=carla.Location(x=x)
    def get_opendrive_id(self):return self.sid
    def get_location(self):return self.pos
class Actors(list):
    def filter(self,pattern):return self
class World:
    def __init__(self,actors,landmarks):self.actors=Actors(actors);self.landmarks=landmarks
    def get_actors(self):return self.actors
    def get_map(self):return SimpleNamespace(get_all_landmarks=lambda:self.landmarks)
def landmark(sid,x):return SimpleNamespace(id=sid,transform=carla.Transform(carla.Location(x=x)))

class Tests(unittest.TestCase):
    def test_native_ids_bind_each_physical_light(self):
        w=World([Actor(1,'a',0),Actor(2,'b',3)],[])
        lamps,binding=bind_lights(w,{'a','b'})
        self.assertEqual(lamps['b'].id,2);self.assertEqual(binding['b']['source'],'native_opendrive_id')
    def test_even_exact_position_cannot_prove_unlabelled_light_control(self):
        with self.assertRaises(RuntimeError):bind_lights(World([Actor(1,'',3)],[landmark('a',3)]),{'a'})
    def test_two_possible_landmarks_are_rejected(self):
        w=World([Actor(1,'',3)],[landmark('a',3),landmark('b',3.001)])
        with self.assertRaises(RuntimeError):bind_lights(w,{'a','b'})
    def test_remote_light_cannot_be_assigned_by_actor_order(self):
        with self.assertRaises(RuntimeError):bind_lights(World([Actor(1,'',4)],[landmark('a',3)]),{'a'})

if __name__=='__main__':unittest.main()
