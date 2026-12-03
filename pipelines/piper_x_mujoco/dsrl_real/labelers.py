"""Manual or tray-label source; X is only a software episode label."""
from dataclasses import dataclass

@dataclass(frozen=True)
class Label:
    key: str
    name: str
    reward: float
    source: str
    stop: bool=False

KEYS={"s":("success",1.),"f":("fail",0.),"x":("abort",-.2),"q":("quit",0.)}

class KeyLabeler:
    source="keys"
    def __init__(self,reader): self.reader=reader
    def ready(self): return self.reader.wait({" ","q"})==" "
    def poll(self,robot):
        k=self.reader.read()
        if k in KEYS:
            name,reward=KEYS[k]
            return Label(k,name,reward,self.source,k=="q")
        return None

class SimLabeler:
    source="simulation_tray"
    def ready(self): return True
    def poll(self,robot):
        s=robot.status
        if s.get("dropped"): return Label("x","abort",-.2,self.source)
        if s.get("placed"): return Label("s","success",1.,self.source)
        return None
