"""Read-only. Summarize local PTY evidence using fixed labels. No device or ROS access."""
import csv
import re
import sys
from pathlib import Path
from collections import Counter

modes = set("normal missing left right tight_left tight_right coast expiry silence lost_write lost_read lost_stop term link_cut kill_reconnect revoke frozen torque button battery calibration mismatch".split())
probes = {'old_report','after_ack','before_select'}
if len(sys.argv) != 2:
    raise SystemExit("결과 폴더를 인수로 지정하세요.")
folder = Path(sys.argv[1])

def read(name):
    path = folder / name
    if not path.is_file():
        raise SystemExit(name + " 파일이 없습니다. 실행 결과 폴더인지 확인하세요.")
    return path.read_text(encoding="utf-8", errors="replace")

def table(name, cases, rounds):
    data = [r for r in csv.DictReader(read(name).splitlines()) if r['version']=='72']
    keys = {(r['case'],int(r['round'])) for r in data}
    expected = {(case,n+1) for case in cases for n in range(rounds)}
    if keys!=expected or len(keys)!=len(data):
        raise SystemExit(name+" #72 행 누락, 중복 또는 형식 불일치")
    return data

def diag(s):
    flags = []
    for token, label in [('no status packet','no_packet'),('OpenCR read failed','read_failed'),
                         ('OpenCR clock stalled','clock_stall'),('OpenCR interlock','interlock'),
                         ('pending=1','overrun'),('trial ended without a final report','no_final'),
                         ('runtime error:', 'runtime_error'),('TimeoutExpired','timeout')]:
        if token.lower() in s.lower():
            flags.append(label)
    m = re.search(r'frame (\d+) guard reason (\d+) sdk fault ([01])',s)
    if m:
        flags.append("frame/reason/sdk=" + "/".join(m.groups()))
    tag = re.search(r'report=(worker|sdk|ack_age|read_age|wheel_age|scan_age|wall_rollback|clock_skew|cycle)\b',s)
    if tag:
        flags.append(tag[1])
    times = [re.search(k+r'_ns=(-?\d+)',s) for k in ('ack_age','read_age','wheel_age','clock_skew')]
    if any(times):
        flags.append("ms=" + "/".join(f'{int(m[1])/1e6:.2f}' if m else '-' for m in times))
    return ' '.join(flags) or '진단값 미기록'

def blocks(text, pattern):
    markers=list(re.finditer(pattern,text,re.M))
    for i,m in enumerate(markers):
        yield m, text[m.end():markers[i+1].start() if i+1<len(markers) else len(text)]

paired=table('paired.csv',set("normal missing left right tight_left tight_right coast expiry silence lost_write lost_read lost_stop term link_cut kill_reconnect".split()),5)
replay=table('replay.csv',probes,3)
output = read('paired.log')
log={(m[3],int(m[1])):s for m,s in blocks(output, r'^Round (\d+) #(68|72) ([a-z_]+)\s*$') if m[2]=='72'}
print('#72 · 오프라인 점검 | ms 순서 ACK/읽기/양륜/시계편차 | 경과 시간은 보고 조회 시점 기준')
print('[원본 시험 실패]')
raw = re.sub(r'\x1b\[[0-9;]*m','',read('72.log'))
total=0
for m,s in blocks(raw,r'^_{3,}[ \t]+(test_[a-z_]+(?:\[[a-z_]+\])?)[ \t]+_{3,}$'):
    case=m[1]
    if case=='test_missing_sample_before_first_motion' or case=='test_process_loss_and_reconnect' or case in {'test_wire['+v+']' for v in modes}:
        print(case,diag(s.split("Captured stderr call")[-1]))
        total+=1
print('구분 가능한 실패 블록',total)
print('[공통 비교] CHECK와 normal·missing | 회차, 판정, 읽기 수, 비영 수, 종료 코드')
for r in paired:
    name,i=r['case'],int(r['round'])
    if name not in ('normal','missing') and r['verdict']=='PASS':
        continue
    verdict='PASS' if r['verdict']=='PASS' else 'CHECK'
    print(f'{name}@{i}',verdict,int(r['reads']),int(r['nonzero']),int(r['exit']),diag(log.get((name,i),'')))
print('missing locked 확인',sum(r['case']=='missing' and r['response']=='missing locked' and r['verdict']=='PASS' for r in paired),'/5')
print('CHECK 중 비영 패킷 0건인 항목',sum(r['verdict']=='CHECK' and int(r['nonzero'])==0 for r in paired))
print('오류 주입 표시 / 통과 횟수')
for name in sorted(probes):
    g=[r for r in replay if r['case']==name]
    print(name,sum(int(r['injected']) for r in g),sum(r['verdict']=='PASS' for r in g))
print('END')
