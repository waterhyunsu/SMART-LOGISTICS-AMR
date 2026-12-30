"""Offline LD08 packet timing. Never modify ROS timestamps or authorize motion.

Supply a binary receipt log and the matching text from test_ld08_order.cpp.
This capture format has one complete 12-ray packet per read after startup.
Ticks identify packets only. Assume uniform slots and a constant packet phase.
The earliest compatible receipt limits the latest possible origin under this
model. Unknown sensor latency, packet phase and transport delay prevent an
absolute acquisition time or a guaranteed bound on its error.
"""
import argparse
import json
from math import isfinite, isnan
from statistics import linear_regression, median
from struct import Struct


_HEADER = Struct('<QQI')
_SLOTS = 12
_WRAP = 30_000


def _packets(stream):
    packets = []
    skipped = 0
    while header := stream.read(_HEADER.size):
        if len(header) != _HEADER.size:
            raise ValueError('short receipt header')
        wall, mono, size = _HEADER.unpack(header)
        if not (wall and mono and 47 <= size < 94):
            raise ValueError('expected one packet per receipt')
        data = stream.read(size)
        if len(data) != size or data[-47:-45] != b'\x54\x2c':
            raise ValueError('invalid packet framing')
        crc = 0
        for value in data[-47:-1]:
            crc ^= value
            for _ in range(8):
                crc = ((crc << 1) ^ (0x4D if crc & 0x80 else 0)) & 255
        tick = int.from_bytes(data[-3:-1], 'little')
        if data[-1] != crc or tick >= _WRAP:
            raise ValueError('invalid packet checksum or tick')
        if packets:
            before, previous, last = packets[-1]
            if wall <= before or mono <= previous:
                raise ValueError('non-monotone receipt')
            delta = (tick-last) % _WRAP
            # Both recorded logs begin with one isolated stale packet, then
            # a short leading fragment before the first continuous packet.
            if size > 47 and len(packets) == 1 and not skipped and delta not in (5, 6):
                skipped = size - 47
                packets.clear()
            elif size != 47 or delta not in (5, 6):
                raise ValueError('packet discontinuity')
        elif size != 47:
            raise ValueError('invalid initial packet')
        packets.append((wall, mono, tick))
    if len(packets) < 3:
        raise ValueError('insufficient packet timing')
    return packets, skipped


def reconstruct(stream, lines):
    """Return timing diagnostics and per-bin arrays without changing the input."""
    packets, skipped = _packets(stream)
    wall, mono, ticks = zip(*packets)
    lookup = {stamp: i for i, stamp in enumerate(wall)}
    elapsed = [0]
    for a, b in zip(ticks, ticks[1:]):
        elapsed.append(elapsed[-1] + (b-a) % _WRAP)
    clock = [t-mono[0] for t in mono]
    tick_ns, offset = linear_regression(elapsed, clock)
    packet_ticks, phase = linear_regression(range(len(packets)), elapsed)
    slot_ns = tick_ns * packet_ticks / _SLOTS
    residual = max(abs(t - (tick_ns*d + offset)) for t, d in zip(clock, elapsed))
    jitter = max(abs(d - (packet_ticks*i + phase)) for i, d in enumerate(elapsed))
    # A packet cannot arrive before its last measurement. Keep the measured
    # receipt separately. This is a model ceiling, never a replacement stamp.
    origins = [t-round((i*_SLOTS + _SLOTS-1)*slot_ns) for i, t in enumerate(mono)]
    origin = min(origins)
    summary = dict(packets=len(packets), skipped_initial_packets=int(bool(skipped)),
                   skipped_prefix_bytes=skipped, wraps=sum(a > b for a, b in zip(ticks, ticks[1:])),
                   slot_ns=slot_ns, tick_ns=tick_ns, max_tick_fit_residual_ns=round(residual),
                   max_packet_fit_residual_ticks=jitter, receipt_spread_ns=max(origins)-origin,
                   absolute_time_verified=False, motion_authorized=False)
    frames = []
    previous = 0
    for line in lines:
        stamp, _, _, *values = line.split()
        stamp = int(stamp)
        if stamp not in lookup or stamp <= previous or not values or len(values) % 4:
            raise ValueError('unmatched or unordered sweep')
        previous = stamp
        count = len(values)//4
        relative, received, latest = ([None]*count for _ in range(3))
        seen = set()
        start = None
        for i in range(count):
            depth, index, tick, slot = values[4*i:4*i+4]
            index, tick, slot = int(index), int(tick), int(slot)
            if index == -1 and isnan(float(depth)) and tick == slot == 0:
                continue
            if (not isfinite(float(depth)) or float(depth) <= 0 or index in seen
                    or not 0 <= index < count or not 0 <= slot < _SLOTS):
                raise ValueError('invalid ray source')
            seen.add(index)
            if start is None:
                # The callback returning this sweep contains the *next*
                # raw rotation's first sample. It can share the last packet.
                first_slot = (slot-index) % _SLOTS
                first_packet = lookup[stamp] - (first_slot+count)//_SLOTS
                start = first_packet*_SLOTS + first_slot
                if start < 0:
                    raise ValueError('incomplete packet history')
            packet, expected = divmod(start+index, _SLOTS)
            if expected != slot or ticks[packet] != tick:
                raise ValueError('packet tick or slot mismatch')
            relative[i] = round(index*slot_ns)
            received[i] = wall[packet]
            latest[i] = origin + round((start+index)*slot_ns)
        if not seen:
            raise ValueError('no measured rays')
        frames.append(dict(received_ns=stamp, relative_ns=relative, packet_received_ns=received,
                           latest_mono_ns=latest))
    if not frames:
        raise ValueError('missing sweeps')
    return dict(summary, frames=len(frames)), frames


def _journal_fit(packets):
    """Fit each observed packet once, including packets shared across turns."""
    keys = sorted(packets)
    if len(keys) < 2:
        return False, None, None
    ticks = [0]
    for a, b in zip(keys, keys[1:]):
        t0, w0, m0 = packets[a]
        t1, w1, m1 = packets[b]
        delta = (t1-t0) % _WRAP
        if not 5*(b-a) <= delta <= 6*(b-a):
            return False, None, None
        if w1 < w0 or m1 < m0:
            raise ValueError('non-monotone packet receipts')
        ticks.append(ticks[-1]+delta)
    elapsed = [packets[k][2]-packets[keys[0]][2] for k in keys]
    if not elapsed[-1]:
        return True, None, None
    tick_ns, offset = linear_regression(ticks, elapsed)
    cadence, _ = linear_regression(keys, ticks)
    error = max(abs(t - (tick_ns*x + offset)) for x, t in zip(ticks, elapsed))
    return True, cadence*tick_ns/_SLOTS, round(error)


def _continues(previous, incoming, packet, last_turn):
    """회전 경계에서 같은 패킷 또는 바로 다음 패킷이 확인된 경우만 잇는다."""
    # 드라이버는 다음 회전의 첫 원시 광선이 들어오면 앞 회전을 발행한다.
    receipt = last_turn['received_ns'], last_turn['received_mono_ns']
    if packet in previous and 0 in incoming:
        return previous[packet] == incoming[0] and incoming[0][1:] == receipt
    # 경계 패킷의 반사가 한쪽에서 전부 걸러졌을 수 있다.
    first = min(incoming)
    a, b = previous.get(packet+first-1), incoming[first]
    return (first <= 1 and a is not None and (a if first else b)[1:] == receipt
            and (b[0]-a[0]) % _WRAP in (5, 6) and a[1] <= b[1] and a[2] <= b[2])


def _time_segment(turns, packets):
    """연속된 원시 슬롯을 한 시계로 추정한다. 수신 시각은 상한으로만 쓴다."""
    _, period, error = _journal_fit(packets)
    if period is not None:
        # 마지막 슬롯이 필터링됐어도 수신은 그 슬롯의 측정 뒤에 일어난다.
        ends = [(w, m, round((k*_SLOTS+_SLOTS-1)*period))
                for k, (_, w, m) in packets.items()]
        wall = min(w-dt for w, _, dt in ends)
        mono = min(m-dt for _, m, dt in ends)
        spread = max(w-dt for w, _, dt in ends)-wall
    for start, frame in turns:
        indices = frame['raw_index']
        n = len(indices)
        relative, model, model_mono = ([None]*n for _ in range(3))
        if period is not None:
            zero = round(start*period)
            for i, k in enumerate(indices):
                if k is None:
                    continue
                offset = round((start+k)*period)
                relative[i] = offset-zero
                if wall+zero > 0 and mono+zero > 0:
                    model[i], model_mono[i] = wall+offset, mono+offset
        frame.update(relative_ns=relative, slot_ns=period, model_acquisition_ns=model,
                     model_acquisition_mono_ns=model_mono, max_tick_fit_residual_ns=error,
                     model_origin_spread_ns=spread if period is not None else None)


def journal(lines):
    """MOVEIT_LD08_ORDER_FILE의 수신 시각과 연속 구간별 균일 간격 모델을 분리한다.

    패킷 수신은 기체 시계가 도약하지 않는다는 가정에서 취득 시각의 상한이다.
    회전 완료까지 경과 시간의 하한은 단조 시계에서만 계산한다. 센서 지연의
    상한을 모르므로 모델 시각으로 취득 하한이나 원본 헤더를 대체하지 않는다.
    """
    frames = []
    previous = (0, 0, 0)
    turns, segment = [], {}
    end = 0
    for line in lines:
        stamp, wall, mono, angle, step, *values = line.split()
        stamp, wall, mono = int(stamp), int(wall), int(mono)
        angle, step = float(angle), float(step)
        if (any(a <= b for a, b in zip((stamp, wall, mono), previous))
                or not isfinite(angle) or not isfinite(step) or step <= 0
                or not values or len(values) % 6):
            raise ValueError('invalid or unordered journal row')
        previous = stamp, wall, mono
        n = len(values)//6
        ranges, indices, received, clocks = ([None]*n for _ in range(4))
        ticks, slots = [None]*n, [None]*n
        packets, seen = {}, set()
        first_slot = None
        for i in range(n):
            depth = float(values[6*i])
            index, tick, slot, rx, rm = map(int, values[6*i+1:6*i+6])
            if isnan(depth) and (index, tick, slot, rx, rm) == (-1, 0, 0, 0, 0):
                continue
            if (not isfinite(depth) or depth <= 0 or index in seen or not 0 <= index < n
                    or not 0 <= tick < _WRAP or not 0 <= slot < _SLOTS
                    or not 0 < rx <= wall or not 0 < rm <= mono):
                raise ValueError('invalid journal ray')
            seen.add(index)
            if first_slot is None:
                first_slot = (slot-index) % _SLOTS
            packet, expected = divmod(first_slot+index, _SLOTS)
            if slot != expected or packets.setdefault(packet, (tick, rx, rm)) != (tick, rx, rm):
                raise ValueError('conflicting packet sources')
            ranges[i], indices[i], received[i], clocks[i] = depth, index, rx, rm
            ticks[i], slots[i] = tick, slot
        consistent, _, _ = _journal_fit(packets)
        packet, slot = divmod(end, _SLOTS)
        if turns and not (consistent and frames[-1]['tick_consistent'] and slot == first_slot
                          and _continues(segment, packets, packet, frames[-1])):
            _time_segment(turns, segment)
            turns, segment, packet = [], {}, 0
        start = packet*_SLOTS+(first_slot or 0)
        end = start+n
        segment.update((packet+k, v) for k, v in packets.items())
        frame = dict(stamp_ns=stamp, received_ns=wall, received_mono_ns=mono,
                     angle_min=angle, angle_increment=step, ranges=ranges,
                     raw_index=indices, packet_stamp=ticks, packet_slot=slots,
                     packet_received_ns=received, packet_mono_ns=clocks,
                     valid_bins=len(seen), tick_consistent=consistent,
                     acquisition_upper_ns=received.copy(),
                     acquisition_lower_ns=[None]*n,
                     age_lower_ns=[None if t is None else mono-t for t in clocks])
        frames.append(frame)
        turns.append((start, frame))
    _time_segment(turns, segment)
    if not frames:
        raise ValueError('empty journal')
    periods = [f['slot_ns'] for f in frames if f['slot_ns'] is not None]
    residuals = [f['max_tick_fit_residual_ns'] for f in frames if f['slot_ns'] is not None]
    valid = sum(f['valid_bins'] for f in frames)
    spreads = [f['model_origin_spread_ns'] for f in frames if f['model_origin_spread_ns'] is not None]
    oldest = [max(t for t in f['age_lower_ns'] if t is not None) for f in frames if f['valid_bins']]
    modeled = sum(t is not None for f in frames for t in f['model_acquisition_ns'])
    return dict(frames=len(frames), valid_bins=valid,
                upper_bound_bins=valid, lower_bound_bins=0, model_bins=modeled,
                max_model_origin_spread_ns=max(spreads, default=None),
                median_oldest_age_lower_ns=median(oldest) if oldest else None,
                max_oldest_age_lower_ns=max(oldest, default=None),
                missing_bins=sum(len(f['ranges']) for f in frames)-valid,
                tick_consistent_frames=sum(f['tick_consistent'] for f in frames),
                timed_frames=len(periods), median_slot_ns=median(periods) if periods else None,
                max_tick_fit_residual_ns=max(residuals, default=None),
                absolute_time_verified=False, motion_authorized=False), frames


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', nargs='?', type=argparse.FileType('rb'))
    parser.add_argument('order', nargs='?', type=argparse.FileType('r'))
    parser.add_argument('--journal', type=argparse.FileType('r'),
                        help='read the stationary MOVEIT_LD08_ORDER_FILE instead')
    parser.add_argument('--rays', action='store_true', help='also print per-bin JSON lines')
    args = parser.parse_args()
    if args.journal and not (args.capture or args.order):
        report, frames = journal(args.journal)
    elif args.capture and args.order and not args.journal:
        report, frames = reconstruct(args.capture, args.order)
    else:
        parser.error('supply either --journal FILE or CAPTURE ORDER')
    print(json.dumps(report))
    if args.rays:
        for frame in frames:
            print(json.dumps(frame))
