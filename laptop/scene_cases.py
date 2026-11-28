"""Match each camera's sampled background to a bounded, in-memory scene catalogue."""
from collections import OrderedDict

import cv2
import numpy as np


def signature(frame):
    small = cv2.resize(frame, (64, 48), interpolation=cv2.INTER_AREA)
    lab = cv2.cvtColor(small, cv2.COLOR_BGR2LAB)
    # Each tile votes separately so a nearby object can occlude part of the scene.
    tiles = lab.reshape(4, 12, 4, 16, 3).transpose(0, 2, 1, 3, 4).reshape(16, 192, 3)
    hist = np.zeros((16, 3, 8), dtype=np.float32)
    for i, tile in enumerate(tiles):
        for c in range(3):
            hist[i,c] = np.bincount(tile[:,c]//32, minlength=8)/len(tile)
    return np.sqrt(hist)


def distance(a, b):
    def compare(view):
        # Hellinger distance. Discard the four tiles with the largest differences.
        tile = np.sqrt(np.mean(np.sum((a-view)**2,axis=2),axis=1)*.5)
        return np.partition(tile,11)[:12].mean()
    return min(compare(b),compare(b[::-1]))


class SceneCases:
    def __init__(self, capacity=12):
        self.references = OrderedDict()
        self.capacity = capacity
        self.active = None
        self.next_id = 1
        self.pending = None
        self.session = None
        self.last = None

    def assign(self, frame, stamp, session):
        desc = signature(frame)
        if session is not self.session or self.last is None or not 0 < stamp-self.last < 1.:
            self.pending = None
        self.session, self.last = session,stamp
        scores = {i:distance(desc,ref) for i,ref in self.references.items()}
        match = min(scores,key=scores.get) if scores else None
        if self.active is not None and scores[self.active] <= .40:
            self.pending = None
            return self.active
        if match is not None and scores[match] > .32:
            match = None
        if self.references:
            if self.pending is None or self.pending[0] != match or distance(desc,self.pending[1]) > .32:
                self.pending = (match,desc,stamp,1)
                return None
            _,ref,start,count = self.pending
            self.pending = (match,ref,start,count+1)
            if count+1 < 3 or stamp-start < .5:
                return None
        if match is None:
            match = self.next_id
            self.next_id += 1
            self.references[match] = desc
            if len(self.references) > self.capacity:
                self.references.popitem(last=False)
        self.references.move_to_end(match)
        self.active, self.pending = match,None
        return match
