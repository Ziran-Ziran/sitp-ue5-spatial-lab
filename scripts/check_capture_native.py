"""Compile/run only standalone Windows CPU capture controls, never UE/UHT/UBT.

Uses an existing MSVC installation discovered by vswhere. No installation or
download is performed. Build products/logs are kept in a NEW output directory.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile


def linked(path):
    path=Path(path).absolute()
    return any(p.is_symlink() or (hasattr(p,'is_junction') and p.is_junction())
               for p in (path,*path.parents))


def check_native(new_output=None):
    if os.name!='nt':
        return dict(status='skipped',reason='Windows_system_SHA256_control_requires_Windows')
    program_files=os.environ.get('ProgramFiles(x86)')
    if not program_files: raise ValueError('vswhere_unavailable')
    vswhere=Path(program_files)/'Microsoft Visual Studio/Installer/vswhere.exe'
    if not vswhere.is_file(): raise ValueError('vswhere_unavailable')
    found=subprocess.run([str(vswhere),'-latest','-products','*','-requires',
        'Microsoft.VisualStudio.Component.VC.Tools.x86.x64','-find','VC/Auxiliary/Build/vcvars64.bat'],
        check=True,capture_output=True,encoding='utf-8',timeout=15)
    candidates=[Path(line.strip()) for line in found.stdout.splitlines() if line.strip()]
    if len(candidates)!=1 or not candidates[0].is_file(): raise ValueError('existing_msvc_unavailable')
    vcvars=candidates[0]
    root=Path(__file__).resolve().parents[1]
    source=root/'ue5/tools/continuous_capture_native_test.cpp'
    if new_output is None:
        # Deliberately retain logs/binaries, including failed builds; never clean a user path.
        output=Path(tempfile.mkdtemp(prefix='sitp-capture-native-'))
    else:
        output=Path(new_output).absolute()
        if linked(output) or output.exists() or not output.parent.is_dir():
            raise ValueError('new_native_output_required')
        output=output.resolve(); output.mkdir()
    if linked(output): raise ValueError('unsafe_native_output')
    environment=dict(os.environ)
    # User compiler defaults must not disable the executable's assertions.
    environment.pop('CL',None); environment.pop('_CL_',None)
    environment.update(SITP_NATIVE_VCVARS=str(vcvars),SITP_NATIVE_SOURCE=str(source),
        SITP_NATIVE_BINARY=str(output/'capture-controls.exe'),SITP_NATIVE_OBJECT=str(output/'capture-controls.obj'))
    script=output/'compile.cmd'
    script.write_text('@echo off\ncall "%SITP_NATIVE_VCVARS%" >nul\n'
        'if errorlevel 1 exit /b 1\n'
        'cl /nologo /EHsc /UNDEBUG /std:c++17 "%SITP_NATIVE_SOURCE%" /Fe:"%SITP_NATIVE_BINARY%" '
        '/Fo:"%SITP_NATIVE_OBJECT%" /link bcrypt.lib\n'
        'exit /b %errorlevel%\n',encoding='ascii',newline='\r\n')
    with (output/'compile.stdout.txt').open('xb') as stdout,(output/'compile.stderr.txt').open('xb') as stderr:
        # Keep every filesystem path out of cmd's command string. A valid path
        # may contain '&' even when it has no spaces and list2cmdline would not quote it.
        build=subprocess.run(['cmd.exe','/d','/c','compile.cmd'],cwd=output,env=environment,
                             stdout=stdout,stderr=stderr,timeout=45,check=False)
    if build.returncode!=0:
        result=dict(status='failed',stage='compile',returncode=build.returncode)
    else:
        executable=output/'capture-controls.exe'
        control=subprocess.run([str(executable)],capture_output=True,timeout=15,check=False)
        cross=subprocess.run([str(executable),'--hash-crosscheck'],capture_output=True,timeout=15,check=False)
        (output/'controls.stdout.txt').write_bytes(control.stdout)
        (output/'controls.stderr.txt').write_bytes(control.stderr)
        (output/'hash-crosscheck.stdout.txt').write_bytes(cross.stdout)
        payload=bytes((i*31+7)%256 for i in range(1048699))
        expected=hashlib.sha256(payload).hexdigest()
        matched=cross.stdout.decode('ascii',errors='strict').strip()==expected
        result=dict(status='passed' if control.returncode==0 and cross.returncode==0 and matched else 'failed',
            stage='CPU_native_controls',control_returncode=control.returncode,crosscheck_returncode=cross.returncode,
            sha256_multiblock_matches_hashlib=matched,sha256_multiblock=expected,
            ue_module_compiled=False,ue_started=False,compiler_family='existing_MSVC')
    files=[source,root/'ue5/GSVSLAM/Source/GSVSLAM/ContinuousSlamCore.h',
           root/'ue5/GSVSLAM/Source/GSVSLAM/ContinuousSlamWindowsHash.h',
           root/'ue5/GSVSLAM/Source/GSVSLAM/ContinuousSlamRoute.h']
    result['source_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    (output/'result.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8',newline='\n')
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,help='NEW directory; keeps build products and logs')
    args=parser.parse_args()
    try: result=check_native(args.out)
    except (OSError,ValueError,subprocess.SubprocessError):
        print(json.dumps(dict(status='failed',error='native_compiler_or_output_unavailable'))); return 2
    print(json.dumps(result,indent=2))
    return 0 if result['status']=='passed' else 77 if result['status']=='skipped' else 2


if __name__=='__main__': raise SystemExit(main())
