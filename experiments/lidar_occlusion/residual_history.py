"""Independent earlier stationary sessions; diagnostic recurrence only.

Inputs are the aggregate unmatched rows of stationary_posts.report. Each
recording contributes at most one vote per current bin. Matching is direct
within one rounded degree and millimetre, as in compare_residuals_1229.
"""
from .recurring import compare_residuals_1229


def _rows(*bins):
    return tuple(dict(bearing_deg=a, range_mm=r, count=n) for a, r, n in bins)


# Aggregate residuals only. See STATIONARY_POSTS.md for the capture sequence.
# In particular the 251-sweep evaluation after adding the model is held out.
BASELINES_1229 = {
    'feed_237': _rows((123, 180, 1), (124, 214, 5)),
    'feed_240': _rows((-54, 174, 1), (123, 179, 3), (123, 214, 1), (124, 214, 1)),
    'peer_244': _rows((123, 180, 1), (123, 184, 1), (123, 185, 1),
                      (123, 214, 1), (124, 214, 1)),
    'peer_245': _rows((123, 188, 1)),
    'peer_251_before_model': _rows((123, 214, 2), (124, 213, 2), (124, 214, 1)),
    'peer_248_before_model': _rows((122, 168, 1), (122, 180, 1)),
}


def _index(rows):
    bins = {}
    for row in rows:
        key = row['bearing_deg'], row['range_mm']
        if key in bins:
            raise ValueError('aggregate duplicate residual bins before comparing')
        bins[key] = row['count']
    return bins


def review_three():
    """Retrospective comparison, excluding the queried 251-sweep session."""
    comparisons = dict(BASELINES_1229)
    comparisons.update({
        'seed_253': _rows((56, 169, 1), (57, 170, 1), (58, 160, 2), (59, 158, 1),
                          (59, 160, 1), (59, 161, 2), (122, 179, 1), (123, 179, 1),
                          (123, 184, 1)),
        'amcl_248': _rows((123, 180, 1)),
        'amcl_249': _rows((123, 191, 1)),
        'amcl_247': _rows((122, 185, 1), (123, 185, 1), (124, 214, 2)),
    })
    result = classify('after_model_251', _rows((122, 180, 1), (123, 185, 1), (124, 213, 1)),
                      prior=comparisons)
    result['retrospective'] = True
    return result


def classify(session, unmatched, *, prior=BASELINES_1229):
    """Compare one held-out recording to earlier sessions of this assembly.

    The caller verifies that recordings are disjoint, stationary, correctly
    named and chronologically earlier. An unchanged external obstacle can
    also recur. The result never assigns a cause or alters a scan.
    """
    if session in prior or any(not isinstance(k, str) or not k.strip()
                               for k in (session, *prior)):
        raise ValueError('expected a distinct held-out session')
    rows = [unmatched, *prior.values()]
    if len({id(r) for r in rows}) != len(rows):
        raise ValueError('reused recording')
    current = _index(unmatched)
    votes = {key: [] for key in current}
    compare_residuals_1229({session: current})  # validate even without history
    for name, entries in prior.items():
        past = _index(entries)
        matches, _ = compare_residuals_1229({session: current, name: past})[session]
        for key in matches:
            votes[key].append(name)
    points = []
    counts = dict(recurring_unverified=0, single_prior_unverified=0, unsupported=0)
    for (a, r), n in sorted(current.items()):
        sources = votes[a, r]
        label = ('recurring_unverified' if len(sources) >= 2 else
                 'single_prior_unverified' if sources else 'unsupported')
        counts[label] += n
        points.append(dict(bearing_deg=a, range_mm=r, count=n, label=label,
                           supported_by=sources))
    return dict(session=session, sessions=len(prior), points=points,
                counts=counts, motion_authorized=False)
