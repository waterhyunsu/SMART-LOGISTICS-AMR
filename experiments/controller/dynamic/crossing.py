"""Ground-truth ablation only. No laser tracking, no ROS velocity output."""


def wait_for_crossing(x, obs):
    # On this straight segment, reserve the crossing before entering it.
    for ox,y,r,_,vy in obs:
        if abs(vy)<.01 or not -.1 < ox-x < 1.65:
            continue
        bound = .22+r+.25
        enter, leave = sorted(((-bound-y)/vy, (bound-y)/vy))
        if enter <= 3.5 and leave >= 0:
            return True
    return False
