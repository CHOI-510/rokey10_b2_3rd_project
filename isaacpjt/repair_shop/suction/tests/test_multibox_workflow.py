"""Mock-backend workflow tests: these do not exercise Isaac Sim or a robot."""
import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from multibox_workflow import WorkflowError, run_order

class FakeBackend:
    def __init__(self):
        self.boxes=[]; self.events=[]; self.serial=0; self.complete=True
    def scan_tray(self):
        self.events.append('scan')
        return {'complete':self.complete, 'boxes':[dict(b) for b in self.boxes]}
    def move_in_tray(self, source, target):
        self.events.append('move')
        item=next(b for b in self.boxes if b['id']==source['id'])
        item.update(x_m=target['target_x_m'],y_m=target['target_y_m'])
    def collect_and_place(self, kind, placement):
        self.events.append('collect:'+kind); self.serial+=1
        self.boxes.append({'id':str(self.serial),'kind':kind,'x_m':placement.center_x_m,'y_m':placement.center_y_m})
    def deliver_tray(self, expected_kinds):
        self.events.append('deliver');self.boxes.clear()
    def return_to_shelf(self): self.events.append('return')

class TestWorkflow(unittest.TestCase):
    def test_two_mixed_trips(self):
        io=FakeBackend()
        self.assertEqual(run_order(2,4,io), [['L','S','S'],['L','S','S']])
        self.assertEqual(io.events.count('deliver'),2)
        self.assertEqual(io.events.count('return'),1)
        self.assertEqual(io.events.count('collect:L'),2)
        self.assertEqual(io.events.count('collect:S'),4)
        for i, event in enumerate(io.events):
            if event=='move': self.assertEqual(io.events[i+1],'scan')
    def test_incomplete_visibility_stops(self):
        io=FakeBackend();io.complete=False
        with self.assertRaises(WorkflowError):run_order(1,0,io)
        self.assertEqual(io.events,['scan'])

if __name__=='__main__': unittest.main()
