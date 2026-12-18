"""Final independent file audit and guarded documentation/source synchronization."""
from pathlib import Path
import hashlib,json,shutil
HERE=Path(__file__).resolve().parent
PROJECT=HERE.parent.parent
REPO=Path('/home/lw/slam-research/fast_lio_ws/src/M3DGR')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
verify=json.loads((HERE/'final-verification.json').read_text())
for rel,digest in verify['artifacts_sha256'].items():assert sha(HERE/rel)==digest,rel
rows=[json.loads(l) for l in (HERE/'results/runs.jsonl').read_text().splitlines()]
assert len(rows)==336 and len({(r['pair'],r['mode'],r['gate_m'],r['initial_id']) for r in rows})==336
assert len([r for r in rows if r['mode']=='archived'])==24
summary=json.loads((HERE/'analysis.json').read_text())
assert len(summary['results'])==24 and len(summary['reproduction'])==24
for r in summary['results']:
    if r['group']=='terminal':assert not r['production_rule_pass']
endpoint={r['mode']:r for r in summary['results'] if r['pair']=='0-382'}
assert endpoint['window']['source_n']==113 and endpoint['single']['source_n']==47
assert endpoint['window']['initial_sensitivity']['translation_max_m']>1.2

names=['FAST-LIO2问题处理与改进复盘.md','FAST-LIO2研究路线与进度.md','FAST-LIO2迭代记录与会话交接.md']
def remove_block(text,start,end):
    a=text.index(start);b=text.index(end,a);return text[:a]+text[b:]
pending=[]
for name in names:
    src=PROJECT/name;dst=REPO/name;new=src.read_text();old=new.replace('最后更新：2026-11-09','最后更新：2026-11-08',1)
    if name==names[0]:old=remove_block(old,'### 2026-11-09：固定原前端','### 2026-11-08：按用户要求结束')
    elif name==names[1]:old=remove_block(old,'**2026-11-09当前状态：','**2026-11-08当前决定：')
    else:
        old=remove_block(old,'**最新结果：固定原前端','**当前主线：')
        old=remove_block(old,'2026-11-09：用户授权的第一步','### 实际代码与配置')
    actual=dst.read_text()
    assert actual in [old,new], 'Concurrent/different document content; refusing overwrite: '+name
    pending.append((src,dst))
dest=REPO/'tools'/HERE.name
small=[p for p in HERE.iterdir() if p.suffix in ['.py','.cpp','.sh','.md']]
for p in small:
    dst=dest/p.name
    assert not dst.exists() or dst.read_bytes()==p.read_bytes(), 'Different existing source: '+str(dst)
for src,dst in pending:shutil.copyfile(src,dst)
dest.mkdir(parents=True,exist_ok=True)
for src in small:shutil.copyfile(src,dest/src.name)
for src,dst in pending:assert sha(src)==sha(dst)
for src in small:assert sha(src)==sha(dest/src.name)
report={'date':'2026-11-09','artifacts_hashes_rechecked':len(verify['artifacts_sha256']),
        'runs_unique_complete':336,'historical_reproductions':24,'trusted_loop_measurement_obtained':False,
        'docs_synced':names,'source_files_synced':[p.name for p in small],
        'large_results_copied':False,'git_committed_or_pushed':False,
        'directory_bytes':sum(p.stat().st_size for p in HERE.rglob('*') if p.is_file()),
        'raw_results_sha256':sha(HERE/'results/runs.jsonl')}
(HERE/'completion-audit.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(report,ensure_ascii=False,indent=2))
