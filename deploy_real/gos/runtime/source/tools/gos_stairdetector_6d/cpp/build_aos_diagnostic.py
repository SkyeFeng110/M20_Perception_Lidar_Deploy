"""Offline-only ARM diagnostic build, reusing inspected release includes/libs."""
import argparse,hashlib,json,os,resource,shlex,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--build',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--sdk-root',type=Path);a=p.parse_args();a.output.mkdir(exist_ok=False)
resource.setrlimit(resource.RLIMIT_AS,(4*1024**3,4*1024**3));os.sched_setaffinity(0,{min(os.sched_getaffinity(0))})
root=Path(__file__).resolve().parent;b=a.build.resolve();flags=b/'CMakeFiles/rl_deploy.dir/flags.make';link=b/'CMakeFiles/rl_deploy.dir/link.txt';data=flags.read_text().splitlines();includes=shlex.split(next(x.split(' = ',1)[1] for x in data if x.startswith('CXX_INCLUDES')))
# Never include/instantiate the robot hardware interface. Reuse only runner,
# basic types and ROS message libraries from the actual existing release.
parts=shlex.split(link.read_text());libs=parts[parts.index(next(x for x in parts if x.startswith('-Wl,-rpath,'))):];libs=[str((b/x).resolve()) if x.endswith('.a') and not x.startswith('/') else x for x in libs]
files=[root/'aos_live_inference.cpp',root/'aos_diagnostic_core.hpp',root/'../include/json.hpp',flags,link,Path(__file__).resolve()]
runner=next((Path(x[2:]) for x in includes if x.startswith('-I') and (Path(x[2:])/'m20_policy_runner.hpp').exists()),None)
if runner is None:raise RuntimeError('actual runner include path missing')
if a.sdk_root:
 old=runner.parent;new=a.sdk_root.resolve()
 includes=['-I'+str(new/Path(x[2:]).relative_to(old)) if x.startswith('-I') and str(Path(x[2:])).startswith(str(old)+'/') else x for x in includes]
 runner=new/'run_policy'
files += [runner/'m20_policy_runner.hpp',runner/'v11_observation_store.hpp',runner/'staircase_packet.hpp',runner.parent/'include/types/common_types.h']
def hashes():return {str(x):hashlib.sha256(x.read_bytes()).hexdigest() for x in files}
before=hashes();obj=a.output/'aos_live_inference.o';cmd=['g++','-O1','-ffp-contract=off','-DNDEBUG','-std=c++17','-pthread']+includes+['-I'+str(root),'-I'+str(root/'../include'),'-c',str(root/'aos_live_inference.cpp'),'-o',str(obj)]
subprocess.run(cmd,check=True,timeout=600)
subprocess.run(['g++',str(obj)]+libs+['-lcrypto','-o',str(a.output/'aos_live_inference_cpp')],check=True,timeout=60)
if before!=hashes():raise RuntimeError('build inputs changed')
r=dict(scope='subscription-only diagnostic, does not start SDK or controller',inputs=before,compile=cmd,binary_sha256=hashlib.sha256((a.output/'aos_live_inference_cpp').read_bytes()).hexdigest());(a.output/'build_receipt.json').write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r,indent=2))
