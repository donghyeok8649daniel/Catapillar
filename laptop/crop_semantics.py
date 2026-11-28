"""Asynchronous per-camera crop detection and online background weighting."""
from collections import OrderedDict
import math
import threading
import time

import cv2
import numpy as np


# Coordinates in the same reduced view used by the roll estimator.
TILES = [(x, y, x+160, y+90) for y in (0,90) for x in (0,160)]


def split_for_time(seconds):
    # Reproducible across reconnects; both cameras receive the same Pi packet key.
    block = int(seconds // 2) % 10
    return "train" if block < 8 else ("validation" if block == 8 else "test")


class LatestByCamera:
    def __init__(self):
        self.items = OrderedDict()
        self.ready = threading.Condition()

    def put(self, channel, item):
        with self.ready:
            self.items[channel] = item
            self.ready.notify()

    def get(self):
        with self.ready:
            self.ready.wait_for(lambda: self.items)
            return self.items.popitem(last=False)


def background_targets(old, image, regions=TILES, exclude=None):
    """Estimate background motion outside detections and evaluate it inside each region."""
    labels = np.full(len(regions), np.nan, dtype=np.float32)
    if old is None:
        return labels
    old, new = [cv2.cvtColor(f, cv2.COLOR_BGR2GRAY) for f in (old, image)]
    points = cv2.goodFeaturesToTrack(old, 200, .015, 6)
    if points is None or len(points) < 20:
        return labels
    end, valid, _ = cv2.calcOpticalFlowPyrLK(old, new, points, None)
    if end is None:
        return labels
    back, reverse, _ = cv2.calcOpticalFlowPyrLK(new, old, end, None)
    if back is None:
        return labels
    good = valid.ravel().astype(bool) & reverse.ravel().astype(bool)
    good &= np.linalg.norm((back-points)[:, 0], axis=1) < 1
    a, b = points[good, 0], end[good, 0]
    if len(a) < 20:
        return labels
    seed = np.ones(len(a),bool)
    if exclude is not None:
        for x,y,r,d in exclude:
            seed &= ~((b[:,0]>=x)&(b[:,0]<r)&(b[:,1]>=y)&(b[:,1]<d))
    if seed.sum() < 20:
        return labels
    affine, mask = cv2.estimateAffinePartial2D(a[seed], b[seed], ransacReprojThreshold=1.8)
    if affine is None or mask.mean() < .65:
        return labels
    agreement = np.linalg.norm(a @ affine[:,:2].T + affine[:,2] - b,axis=1) < 1.8
    if (seed & agreement).sum() < 12 or np.any(np.ptp(b[seed & agreement], axis=0) < [160,90]):
        return labels
    for i,(x,y,r,d) in enumerate(regions):
        inside = (b[:,0]>=x)&(b[:,0]<r)&(b[:,1]>=y)&(b[:,1]<d)
        if inside.sum() >= 6:
            vote = agreement[inside].mean()
            if vote >= .8 or vote <= .3:
                labels[i] = vote
    return labels


class ObjectBeliefs:
    """A binary Bayes filter per detected object. Probabilities use provisional likelihoods."""
    def __init__(self):
        self.tracks = {}
        self.next_id = 1

    def update(self, stamp, boxes, evidence, learned=None):
        self.tracks = {i:t for i,t in self.tracks.items() if 0 <= stamp-t[0] < .8}
        unused = set(self.tracks)
        result = []
        for index in np.argsort(-boxes[:,4]):
            x,y,r,d,conf,cls = boxes[index,:6]
            best, best_iou = None,.2
            for i in unused:
                _, old_cls, p, old = self.tracks[i]
                if old_cls != cls:
                    continue
                l,t,h,k = old
                area = max(0,min(r,h)-max(x,l))*max(0,min(d,k)-max(y,t))
                iou = area/max(1,(r-x)*(d-y)+(h-l)*(k-t)-area)
                if iou > best_iou:
                    best,best_iou = i,iou
            if best is None:
                best = self.next_id
                self.next_id += 1
                prior = .5
            else:
                unused.remove(best)
                last,_,p,_ = self.tracks[best]
                prior = .5+(p-.5)*math.exp(-(stamp-last)/1.0)
            vote = evidence[index]
            # Use one likelihood per observation. Learned scores are correlated with geometry.
            increment = 0.
            source = "prior"
            if np.isfinite(vote):
                increment = (2*vote-1)*math.log(4)
                source = "flow"
            elif learned is not None:
                tile = int((x+r)/2 >= 160)+2*int((y+d)/2 >= 90)
                increment = (2*learned[tile]-1)*math.log(1.4)
                source = "appearance"
            odds = prior/(1-prior)*math.exp(float(conf)*increment)
            probability = float(np.clip(odds/(1+odds),.04,.96))
            self.tracks[best] = (stamp,cls,probability,(x,y,r,d))
            result.append(dict(id=best,box=[float(v) for v in (x,y,r,d)],cls=int(cls),
                               background=probability,evidence=source))
        return result


class OnlineBackground:
    def __init__(self):
        import torch
        from torchvision.models import convnext_tiny, ConvNeXt_Tiny_Weights
        self.torch = torch
        self.device = "cuda" if torch.cuda.is_available() else "cpu"
        net = convnext_tiny(weights=ConvNeXt_Tiny_Weights.DEFAULT).to(self.device).eval()
        net.classifier[2] = torch.nn.Identity()
        self.encoder = net.requires_grad_(False)
        self.head = torch.nn.Linear(768, 1).to(self.device)
        torch.nn.init.zeros_(self.head.weight)
        torch.nn.init.zeros_(self.head.bias)
        self.optimizer = torch.optim.SGD(self.head.parameters(), lr=.005, weight_decay=.005)
        self.mean = torch.tensor([.485,.456,.406], device=self.device)[None,:,None,None]
        self.std = torch.tensor([.229,.224,.225], device=self.device)[None,:,None,None]

    def step(self, crops, labels, train):
        torch = self.torch
        batch = np.stack([cv2.resize(c,(96,96))[:,:,::-1] for c in crops])
        tensor = torch.from_numpy(batch).permute(0,3,1,2).to(self.device).float()/255
        with torch.no_grad():
            features = self.encoder((tensor-self.mean)/self.std)
        logits = self.head(features).flatten()
        scores = logits.detach().sigmoid().cpu().numpy()
        valid = np.flatnonzero(np.isfinite(labels))
        if train and len(valid):
            targets = torch.from_numpy(labels[valid]).to(self.device)
            indices = torch.as_tensor(valid,device=self.device)
            loss = torch.nn.functional.binary_cross_entropy_with_logits(logits[indices], targets)
            self.optimizer.zero_grad()
            loss.backward()
            torch.nn.utils.clip_grad_norm_(self.head.parameters(), 1.)
            self.optimizer.step()
        return scores, bool(train and len(valid))


class CropSemantics:
    def __init__(self, weights, hz):
        self.weights = weights
        self.hz = hz
        self.previous = [None,None]
        self.next_due = [-math.inf]*2
        self.queues = {k:LatestByCamera() for k in ("yolo","convnext")}
        self.lock = threading.Lock()
        self.results = {k:[None,None] for k in self.queues}
        self.states = {k:"loading" for k in self.queues}
        if not weights:
            self.states["yolo"] = "off"
        self.completed = {k:[0,0] for k in self.queues}
        self.updates = [0,0]
        self.train_classes = np.zeros((2,2),dtype=np.int64)
        self.metrics = {s:dict(batches=0, labels=0, correct=0, loss_sum=0.) for s in ("train","validation","test")}

    def start(self):
        for kind in self.queues:
            if self.states[kind] != "off":
                threading.Thread(target=self.work, args=(kind,), name="crop-"+kind, daemon=True).start()

    def submit(self, channel, frame, stamp, session, packet_time):
        split = split_for_time(packet_time)
        old = self.previous[channel]
        self.previous[channel] = (session, stamp, frame, split)
        adjacent = old and old[0] is session and 0 < stamp-old[1] < .4
        if not adjacent:
            self.next_due[channel] = stamp
        if stamp + 1e-8 < self.next_due[channel]:
            return
        interval = 1/self.hz
        self.next_due[channel] += (1+math.floor(max(0.,stamp-self.next_due[channel])/interval))*interval
        for kind, jobs in self.queues.items():
            if self.states[kind] not in ("off","unavailable"):
                previous = old[2] if adjacent and old[3] == split else None
                jobs.put(channel, (session,stamp,frame,previous,split))

    def work(self, kind):
        try:
            if kind == "yolo":
                from ultralytics import YOLO
                model = YOLO(str(self.weights), task="detect")
                beliefs = [ObjectBeliefs(), ObjectBeliefs()]
                sessions = [None,None]
            else:
                model = OnlineBackground()
            self.states[kind] = "ready"
            while True:
                channel,(session,stamp,raw,previous,split) = self.queues[kind].get()
                image = cv2.resize(raw,(320,180))
                crops = [image[y:b,x:r] for x,y,r,b in TILES]
                updated = False
                if kind == "yolo":
                    detections = model.predict(crops,imgsz=256,device="cpu",verbose=False)
                    boxes = []
                    for (x,y,_,_),result in zip(TILES,detections):
                        data = result.boxes.data.cpu().numpy().copy()
                        data[:,[0,2]] += x
                        data[:,[1,3]] += y
                        boxes.append(data)
                    boxes = np.concatenate(boxes)
                    boxes = boxes[np.argsort(-boxes[:,4])[:12]]
                    old = cv2.resize(previous,(320,180)) if previous is not None else None
                    evidence = background_targets(old,image,boxes[:,:4],exclude=boxes[:,:4]) if len(boxes) else []
                    if sessions[channel] is not session:
                        beliefs[channel] = ObjectBeliefs()
                        sessions[channel] = session
                    # A head trained only on stationary scenery cannot identify independent motion.
                    with self.lock:
                        balanced = self.train_classes[channel].min() >= 4
                    learned = self.recent("convnext",channel,stamp,session) if balanced else None
                    value = beliefs[channel].update(stamp,boxes,evidence,learned)
                    for track in value:
                        track["class_name"] = model.names[track["cls"]]
                else:
                    old = cv2.resize(previous,(320,180)) if previous is not None else None
                    labels = background_targets(old,image)
                    value,updated = model.step(crops, labels, train=split=="train")
                with self.lock:
                    self.results[kind][channel] = (session,stamp,value,time.monotonic())
                    self.completed[kind][channel] += 1
                    self.updates[channel] += int(updated)
                    if kind == "convnext":
                        m = self.metrics[split]
                        valid = np.isfinite(labels)
                        scores = np.clip(value[valid],1e-6,1-1e-6)
                        y = labels[valid]
                        if split == "train":
                            self.train_classes[channel] += [int((y < .5).sum()),int((y >= .5).sum())]
                        m["batches"] += 1
                        m["labels"] += int(valid.sum())
                        m["correct"] += int(((scores>=.5)==(y>=.5)).sum())
                        m["loss_sum"] -= float(np.sum(y*np.log(scores)+(1-y)*np.log1p(-scores)))
        except Exception as error:
            self.states[kind] = "unavailable"
            print(f"{kind} crop worker unavailable: {error}",flush=True)

    def recent(self, kind, channel, stamp, session):
        with self.lock:
            result = self.results[kind][channel]
        if result and result[0] is session and 0 <= stamp-result[1] <= min(.5,2/self.hz):
            return result[2]
        return None

    def status(self):
        with self.lock:
            return dict(crop_hz=self.hz, workers=self.states.copy(), updates=self.updates.copy(),
                        split={s:dict(batches=m["batches"],labels=m["labels"],
                                      agreement=m["correct"]/m["labels"] if m["labels"] else None,
                                      bce=m["loss_sum"]/m["labels"] if m["labels"] else None)
                               for s,m in self.metrics.items()},
                        tracks=[r[2] if r and time.monotonic()-r[3] < .6 else [] for r in self.results["yolo"]],
                        batches={k:v.copy() for k,v in self.completed.items()})
