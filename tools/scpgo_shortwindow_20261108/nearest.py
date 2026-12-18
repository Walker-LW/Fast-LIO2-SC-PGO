import ctypes as ct
import numpy as np
lib=ct.CDLL('/out/libnearest.so')
ptr=ct.c_void_p
lib.make_tree.argtypes=[ptr,ct.c_int];lib.make_tree.restype=ptr
lib.query_tree.argtypes=[ptr,ptr,ct.c_int,ct.c_int,ptr,ptr];lib.query_tree.restype=ct.c_int
lib.free_tree.argtypes=[ptr]
class cKDTree:
    def __init__(self,a):
        a=np.ascontiguousarray(a,dtype=np.float32);self.handle=lib.make_tree(a.ctypes.data,len(a))
    def query(self,a,k=1):
        a=np.ascontiguousarray(a,dtype=np.float32);d=np.empty((len(a),k),np.float32);ids=np.empty((len(a),k),np.int32)
        assert lib.query_tree(self.handle,a.ctypes.data,len(a),k,d.ctypes.data,ids.ctypes.data)==0
        return (np.sqrt(d[:,0].astype(float)),ids[:,0]) if k==1 else (np.sqrt(d.astype(float)),ids)
    def __del__(self):
        if getattr(self,'handle',None):lib.free_tree(self.handle)
def validate():
    r=np.random.RandomState(42);a=r.normal(size=(64,3)).astype('f4');b=r.normal(size=(13,3)).astype('f4')
    d,i=cKDTree(a).query(b,10);brute=np.sqrt(((b[:,None,:].astype(float)-a[None,:,:])**2).sum(axis=2));order=np.argsort(brute,axis=1)[:,:10]
    assert np.array_equal(i,order);assert np.allclose(d,np.take_along_axis(brute,order,axis=1),atol=1e-6)
if __name__=='__main__':validate();print('Nearest-neighbor wrapper checked against brute-force distances')
