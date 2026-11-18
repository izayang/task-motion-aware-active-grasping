"""Manage one private local GraspGen worker in its isolated environment."""
import atexit,os,subprocess,tempfile,time
from multiprocessing.connection import Client
from pathlib import Path


class GraspGenClient:
    def __init__(self):
        root=Path(__file__).resolve().parents[2]
        self.directory=tempfile.TemporaryDirectory(prefix='part-graspgen-',dir='/tmp')
        self.socket=str(Path(self.directory.name)/'worker.sock')
        out=Path(os.environ['BASELINE_OUTPUT'])
        self.log=(out/'graspgen_worker.log').open('a')
        env=dict(os.environ);env.pop('PYTHONPATH',None);env.pop('PYTHONHOME',None)
        env.update(OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1')
        self.process=subprocess.Popen([os.environ.get('GRASPGEN_PYTHON',str(root/'.local/envs/graspgen/bin/python')),
            str(root/'scripts/part_grasp/graspgen_worker.py'),self.socket],
            env=env,stdout=self.log,stderr=subprocess.STDOUT)
        self.connection=None;atexit.register(self.close)
        deadline=time.monotonic()+90
        while not Path(self.socket).exists():
            if self.process.poll() is not None:raise RuntimeError('GraspGen worker exited; see graspgen_worker.log')
            if time.monotonic()>deadline:raise TimeoutError('GraspGen model startup timeout')
            time.sleep(.1)
        self.connection=Client(self.socket,family='AF_UNIX')

    def predict(self,**request):
        self.connection.send(request)
        if not self.connection.poll(90):raise TimeoutError('GraspGen inference timeout')
        response=self.connection.recv()
        if 'error' in response:raise RuntimeError(response['error'])
        return response

    def close(self):
        if self.connection is not None:
            try:self.connection.send(None);self.connection.close()
            except (BrokenPipeError,EOFError,OSError):pass
            self.connection=None
        if self.process.poll() is None:
            try:self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:self.process.terminate();self.process.wait(timeout=5)
        self.log.close();self.directory.cleanup()
