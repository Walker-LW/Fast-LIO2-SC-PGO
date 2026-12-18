from pathlib import Path
import shutil,json,hashlib
H=Path('/mnt/d/projects/fast-lio2-learning/tools/scpgo_shutdown_measurement_20261112');root=H.parent.parent
repo=Path('/home/lw/slam-research/fast_lio_ws/src/M3DGR')
entry=(H/'status-entry.md').read_text().strip()
names=['FAST-LIO2迭代记录与会话交接.md','FAST-LIO2研究路线与进度.md','FAST-LIO2问题处理与改进复盘.md']
backup=H/'documentation-before';backup.mkdir(exist_ok=False)
for label,base in [('windows',root),('wsl',repo)]:
 for i,name in enumerate(names):
  p=base/name;raw=p.read_bytes();(backup/(label+'-'+str(i)+'.md')).write_bytes(raw)
  s=raw.decode('utf-8-sig').replace('\r\n','\n');assert entry not in s
  s=s.replace('最后更新：2026-11-09','最后更新：2026-11-12')
  if i==0:s=s.replace('## 2. 当前实现与验证状态\n','## 2. 当前实现与验证状态\n\n'+entry+'\n',1)
  elif i==1:
   pos=s.index('\n\n',s.index('最后更新：'));s=s[:pos]+'\n\n'+entry+s[pos:]
  else:
   marker='## 问题与改进处理记录\n';s=s.replace(marker,marker+'\n### 2026-11-12：真实后端关停修复与范围/评分耦合核查\n\n'+entry+'\n',1)
  p.write_bytes(s.replace('\n','\r\n').encode() if b'\r\n' in raw else s.encode())
# Code snapshot for Windows review; actual canonical source remains in WSL.
src=repo/'baseline_systems/Fast_LIO2_M3DGR/src/SC-PGO/src/laserPosegraphOptimization.cpp'
shutil.copy2(src,H/'canonical-after.cpp')
print('DOCUMENTATION_UPDATED_WITHOUT_REPLACING_EXISTING_HISTORY')
