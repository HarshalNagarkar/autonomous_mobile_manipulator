"""Run directly with python3 PorterProject.zip on Ubuntu 24.04."""
from pathlib import Path
import os,sys,zipfile,tempfile
home=Path.home()
project=home/'PorterProject'
marker='.porter-project-v1'
if not project.exists():
    with tempfile.TemporaryDirectory(dir=home) as tmp:
        with zipfile.ZipFile(sys.argv[0]) as archive:
            for item in archive.namelist():
                if item.startswith('PorterProject/') and '..' not in Path(item).parts:
                    archive.extract(item,tmp)
        (Path(tmp)/'PorterProject').rename(project)
elif not (project/marker).is_file():
    sys.exit('An unrelated ~/PorterProject already exists. Extract the ZIP elsewhere and run bash start.sh from the extracted project.')
print('Project folder:',project,flush=True)
os.execvp('bash',['bash',str(project/'start.sh'),*sys.argv[1:]])
