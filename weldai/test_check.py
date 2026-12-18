"""The checker must stop bad answers."""
import weld_ai as w, read_part as rp, copy
P = rp.load("demo_part.step"); S = rp.joints(P); ok = dict(understood="", questions=[], material="mild steel", welds=[dict(seam="S3", leg_mm=3, wire_speed_m_min=6.2, volts=18.2, reason="")])
def t(change, expect):
    a = copy.deepcopy(ok); change(a); b = w.check(a, P, S); assert (not b) == (expect is None) and (expect is None or any(expect in x for x in b)), (expect, b)
t(lambda a: None, None); t(lambda a: a["welds"][0].update(seam="S77"), "does not exist"); t(lambda a: a["welds"][0].update(leg_mm=6), "leg"); t(lambda a: a["welds"][0].update(volts=35), "volts")
t(lambda a: a.update(material="aluminium"), "Material"); t(lambda a: a.pop("material"), "Material"); t(lambda a: a["welds"].append(a["welds"][0]), "twice"); t(lambda a: a["welds"][0].update(wire_speed_m_min=8.4), "wire speed"); t(lambda a: a["welds"].clear(), "No welds")
a, b, _, S_ = w.plan("demo_part.step", "", replay=dict(understood="", questions=["Which material?"], welds=[dict(seam="S77", leg_mm=3, wire_speed_m_min=6, volts=18, reason="")])); w.show(a, b, S_); assert not b     # a question next to a made-up seam must not crash
print("checker ok"); print("travel at leg 4, 6.6 m/min: %.1f mm/s" % w.travel(dict(leg_mm=4, wire_speed_m_min=6.6)))
