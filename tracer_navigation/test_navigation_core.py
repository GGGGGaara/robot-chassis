import math
import pytest
from tracer_bringup.navigation_core import GoalRegistry,arrival,vector


def registry():
    return GoalRegistry({'frame_id':'map','units':'m','map_sha256':'a'*64,
                         'locations':{'A':[0.,0.,0.],'B':[1.,0.,0.]}},'a'*64)


def request(**kwargs):
    return dict(frame='map',units='m',map_sha256='a'*64,task_id='1'*32,**kwargs)


def test_named_and_unknown():
    r=registry();assert r.resolve('B','any')==[1.,0.,0.]
    with pytest.raises(ValueError,match='unknown_target'):r.resolve('missing','any')


def test_relative_goal_frozen_and_single_use():
    r=registry();v=r.register(request(offset=[1.,0.]),[2.,3.,math.pi/2],now=10.)
    assert v['goal'][:2]==pytest.approx([2.,4.])
    assert r.resolve(v['name'],'1'*32,now=11.)==v['goal']
    with pytest.raises(ValueError):r.resolve(v['name'],'1'*32,now=11.)


def test_registration_owner_and_expiry():
    r=registry();v=r.register(request(goal=[1.,0.]),[0.,0.,0.],now=10.)
    with pytest.raises(ValueError):r.resolve(v['name'],'2'*32,now=11.)
    with pytest.raises(ValueError):r.resolve(v['name'],'1'*32,now=131.)


@pytest.mark.parametrize('bad',[{'map_sha256':'b'*64},{'units':'cm'},{'frame':'odom'},
    {'task_id':'reuse'},{'offset':[1,0]},{'goal':[float('nan'),0]},{'goal':[16,0]}, {'yaw_rad':float('inf')}])
def test_invalid_registration(bad):
    r=registry();value=request(goal=[1.,0.]);value.update(bad)
    with pytest.raises(ValueError):r.register(value,[0.,0.,0.])


def test_tolerance_and_yaw_wrap():
    assert arrival([1.,0.,-math.pi+.01],[1.,0.,math.pi-.01])[0]
    assert not arrival([1.3,0.,0.],[1.,0.,0.])[0]
    assert not arrival([1.,0.,.3],[1.,0.,0.])[0]
