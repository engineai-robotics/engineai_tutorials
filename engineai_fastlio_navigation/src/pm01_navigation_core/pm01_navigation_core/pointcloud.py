"""Sensor geometry shared by navigation nodes."""
import numpy as np

def read_xyz(msg, *, copy=True):
    """Read organized or packed XYZ. Internal readers can borrow the message buffer."""
    fields={f.name:f for f in msg.fields}
    names, formats, offsets=[],[],[]
    for name in ('x','y','z'):
        f=fields[name]
        if f.datatype not in (7,8): raise ValueError('Expected floating XYZ fields')
        names.append(name); offsets.append(f.offset)
        formats.append(('>' if msg.is_bigendian else '<')+('f4' if f.datatype==7 else 'f8'))
    scalar = np.dtype(formats[0])
    if (not copy and formats.count(formats[0]) == 3 and
            offsets == [offsets[0] + i * scalar.itemsize for i in range(3)] and
            offsets[-1] + scalar.itemsize <= msg.point_step):
        if not msg.height or not msg.width:
            return np.empty((0, 3), dtype=scalar)
        xyz = np.ndarray((msg.height, msg.width, 3), dtype=scalar, buffer=msg.data,
                         offset=offsets[0], strides=(msg.row_step, msg.point_step, scalar.itemsize))
        xyz = xyz.reshape(-1, 3)
        xyz.setflags(write=False)
        return xyz
    dtype=np.dtype({'names':names,'formats':formats,'offsets':offsets,'itemsize':msg.point_step})
    data=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,
                    strides=(msg.row_step,msg.point_step))
    return np.column_stack([data[k].ravel() for k in names])


def points_array(msg):
    return read_xyz(msg, copy=False).astype(np.float32, copy=False)
