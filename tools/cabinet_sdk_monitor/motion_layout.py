"""Supported 222 MotionStatus schema; v1 has no raw structure evidence."""
import binascii
import struct

NAMES = ['motion_line', 'motion_line_sdk', 'inpos', 'err_add_line', 'queue',
         'active_queue', 'queue_full', 'paused', 'isOnLimit', 'isInEstop', 'isInCollision']
BOOL_FIELDS = [2, 3, 6, 7, 8, 9, 10]
OFFSETS = [index * 4 for index in range(11)]
SIZE = 44
ALIGNMENT = 4


def layout_id():
    value = 222
    for part in [SIZE, ALIGNMENT, 4, 4, 1]:
        value = (value * 131 + part) & 0x7fffffffffffffff
    for index, offset in enumerate(OFFSETS):
        for part in [offset, 4, 2 if index in BOOL_FIELDS else 1]:
            value = (value * 131 + part) & 0x7fffffffffffffff
    return value


def decode(record, raw_record):
    if record['api'] != 1:
        return None
    if record['version'] == 1:
        return dict(available=False, reason='v1 did not capture structure bytes')
    if record['kind'] != 2 or record['ret'] != 0 or not record['valid']:
        return dict(available=False, reason='entry/failure/exception output not interpreted')
    if (record['i'][7] != layout_id() or record['i'][14] != SIZE or record['i'][15] != 1):
        raise ValueError('unsupported MotionStatus layout at file offset %d; decoding refused' % record['file_offset'])
    payload = raw_record[136:136 + SIZE]
    fields = dict(zip(NAMES, struct.unpack('<11i', payload)))
    projection = [fields[name] for name in ['isOnLimit', 'isInEstop', 'isInCollision',
                                           'paused', 'inpos', 'queue', 'active_queue']]
    if projection != record['i'][:7]:
        raise ValueError('MotionStatus scalar/byte mismatch at offset %d' % record['file_offset'])
    return dict(available=True, layout_id=layout_id(), sizeof=SIZE, byte_order='little',
                encoding_version=1, raw_hex=binascii.hexlify(payload).decode('ascii'),
                fields=fields, noncanonical_BOOL=[name for index, name in enumerate(NAMES)
                                                 if index in BOOL_FIELDS and fields[name] not in (0, 1)])
