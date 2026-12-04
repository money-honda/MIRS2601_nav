"""Session-only face identities. No biometric data leaves this object.

Fixed references avoid gradual identity drift. Ambiguous matches, duplicate
matches in a frame, and missing faces never inherit the selected person's ID.
"""
import threading
import time
import numpy as np
from recognition_settings import SETTINGS


def unit(vector):
    if vector is None:return None
    vector=np.asarray(vector,dtype=np.float32).reshape(-1)
    norm=float(np.linalg.norm(vector))
    if vector.size!=128 or not np.all(np.isfinite(vector)) or norm<1e-6:return None
    return vector/norm


class IdentitySession:
    def __init__(self,threshold=None,margin=None,enroll_hits=None,confirm_hits=None):
        threshold=SETTINGS.face_match_threshold if threshold is None else threshold
        margin=SETTINGS.face_match_margin if margin is None else margin
        enroll_hits=SETTINGS.enroll_hits if enroll_hits is None else enroll_hits
        confirm_hits=SETTINGS.confirm_hits if confirm_hits is None else confirm_hits
        self.lock=threading.RLock()
        self.threshold,self.margin=threshold,margin
        self.enroll_hits,self.confirm_hits=enroll_hits,confirm_hits
        self.references={}
        self.candidates=[]
        self.streaks={}
        self.selected_id=None
        self.next_id=1

    def update(self,vectors,now=None):
        now=time.monotonic() if now is None else now
        vectors=[unit(v) for v in vectors]
        with self.lock:
            self.candidates=[c for c in self.candidates if now-c['time']<=2.]
            output=[dict(person_id=None,identity_state='face_unavailable') for _ in vectors]
            proposed={}
            for i,v in enumerate(vectors):
                if v is None:continue
                scores=sorted([(float(v@r),pid) for pid,r in self.references.items()],reverse=True)
                best=scores[0] if scores else (-1.,None)
                second=scores[1][0] if len(scores)>1 else -1.
                if best[0]>=self.threshold and best[0]-second>=self.margin:
                    proposed.setdefault(best[1],[]).append(i)
                elif best[0]>=.30:
                    output[i]['identity_state']='ambiguous'
                else:
                    output[i]['identity_state']='enrolling'
            seen_ids=set()
            for pid,indices in proposed.items():
                if len(indices)>1:
                    for i in indices:output[i]['identity_state']='ambiguous'
                    continue
                i=indices[0];last,hits=self.streaks.get(pid,(-100.,0))
                hits=hits+1 if now-last<=1. else 1
                self.streaks[pid]=(now,hits);seen_ids.add(pid)
                output[i]=dict(person_id=pid if hits>=self.confirm_hits else None,
                               identity_state='confirmed' if hits>=self.confirm_hits else 'confirming')
            for pid in list(self.streaks):
                if pid not in seen_ids:self.streaks.pop(pid)
            used=set()
            # New IDs require multiple consistent observations, never one frame.
            for i,v in enumerate(vectors):
                if output[i]['identity_state']!='enrolling':continue
                choices=sorted([(float(v@c['vector']),j) for j,c in enumerate(self.candidates) if j not in used],reverse=True)
                if choices and choices[0][0]>=SETTINGS.enrollment_similarity:
                    score,j=choices[0]
                    if len(choices)>1 and score-choices[1][0]<self.margin:
                        output[i]['identity_state']='ambiguous';continue
                    c=self.candidates[j];used.add(j)
                    c['vector']=unit(c['vector']*c['hits']+v);c['hits']+=1;c['time']=now
                else:
                    if len(self.candidates)>=8:
                        output[i]['identity_state']='ambiguous';continue
                    j=len(self.candidates);self.candidates.append(dict(vector=v.copy(),hits=1,time=now));used.add(j)
                    c=self.candidates[j]
                if c['hits']>=self.enroll_hits and len(self.references)<16:
                    pid=f'P{self.next_id:02d}';self.next_id+=1
                    self.references[pid]=c['vector'].copy();c['time']=-100.
                    self.streaks[pid]=(now,self.confirm_hits)
                    output[i]=dict(person_id=pid,identity_state='confirmed')
            return output

    def select(self,pid):
        with self.lock:
            if pid not in self.references:raise ValueError('Unknown person')
            self.selected_id=pid

    def release(self):
        with self.lock:self.selected_id=None

    def public(self,people,fresh):
        with self.lock:
            visible=fresh and any(p.get('person_id')==self.selected_id and p.get('identity_state')=='confirmed' for p in people)
            return dict(selected_id=self.selected_id,
                        state='visible' if self.selected_id and visible else 'waiting' if self.selected_id else 'unselected',
                        registered_count=len(self.references),persistent=False)
