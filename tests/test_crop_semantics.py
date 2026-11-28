import unittest
from collections import Counter

import numpy as np

from laptop.crop_semantics import ObjectBeliefs, OnlineBackground, split_for_time
from laptop.display_roll import RateNotch, DisplayRoll


class CropLearningTests(unittest.TestCase):
    def test_bayes_tracks_reward_decay_penalty_and_expiry(self):
        tracker = ObjectBeliefs()
        box = np.array([[10,10,60,50,.9,73]])
        def detect(t, vote):
            return tracker.update(t,box,[vote])[0]
        initial = detect(0,1.)
        positive = detect(.25,1.)
        neutral = detect(.5,np.nan)
        negative = detect(.75,0.)
        self.assertEqual(initial["id"],negative["id"])
        self.assertGreater(positive["background"],initial["background"])
        self.assertGreater(positive["background"],neutral["background"])
        self.assertLess(negative["background"],neutral["background"])
        self.assertNotEqual(detect(2,np.nan)["id"],initial["id"])

    def test_grouped_time_split(self):
        self.assertEqual(Counter(split_for_time(i/4) for i in range(160)),
                         {"train":128,"validation":16,"test":16})
        self.assertEqual([split_for_time(t) for t in (15.99,16,18,20)],["train","validation","test","train"])

    def test_held_out_labels_do_not_update_head(self):
        import torch
        model = OnlineBackground.__new__(OnlineBackground)
        model.torch, model.device = torch,"cpu"
        model.encoder = torch.nn.Sequential(torch.nn.AdaptiveAvgPool2d(1),torch.nn.Flatten())
        model.head = torch.nn.Linear(3,1)
        model.optimizer = torch.optim.SGD(model.head.parameters(),lr=.1)
        model.mean,model.std = 0.,1.
        crops = [np.full((90,160,3),100,np.uint8)]*4
        labels = np.ones(4,np.float32)
        before = model.head.weight.detach().clone()
        _, updated = model.step(crops,labels,train=False)
        self.assertFalse(updated)
        self.assertTrue(torch.equal(before,model.head.weight))
        _, updated = model.step(crops,labels,train=True)
        self.assertTrue(updated)
        self.assertFalse(torch.equal(before,model.head.weight))

    def test_notch_preserves_slow_roll_and_removes_centre(self):
        t = np.arange(0,12,1/30)
        for hz, low, high in [(1,.95,1.05),(4,0,.015)]:
            signal = np.sin(2*np.pi*hz*t)
            notch = RateNotch(4)
            output = np.array([notch.apply(x,1/30) for x in signal])
            ratio = np.linalg.norm(output[-90:])/np.linalg.norm(signal[-90:])
            self.assertLess(ratio,high)
            self.assertGreaterEqual(ratio,low)
        self.assertEqual(notch.apply(7,.2),7)

    def test_reference_expires_on_missing_view(self):
        roll = DisplayRoll()
        im = np.random.default_rng(4).integers(0,255,(180,320,3),dtype=np.uint8)
        roll.observe(0,im,1.)
        self.assertEqual(roll.orientation(),"unknown")
        roll.anchor.set()
        roll.observe(0,im,1.1)
        self.assertEqual(roll.orientation(),"upright")
        roll.observe(0,im,2.)
        self.assertEqual(roll.orientation(),"unknown")
