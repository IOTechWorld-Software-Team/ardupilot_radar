#!/usr/bin/env python3
'''
sign an ArduPilot APJ firmware with a private key
'''

import sys
import struct
import json, base64, zlib
import make_secure_fw_abin as abin_sign

try:
    import monocypher
except ImportError:
    print("Please install monocypher with: python3 -m pip install pymonocypher")
    sys.exit(1)

key_len = 32
sig_len = 64
sig_version = 30437
descriptor = b'\x41\xa3\xe5\xf2\x65\x69\x92\x07'

if len(sys.argv) < 3:
    print("Usage: make_secure_fw.py APJ_FILE PRIVATE_KEYFILE")
    sys.exit(1)

def to_unsigned(i):
    '''convert a possibly signed integer to unsigned'''
    if i < 0:
        i += 2**32
    return i

apj_file = sys.argv[1]
key_file = sys.argv[2]

# open apj file
apj = open(apj_file, 'r').read()

# decode json in apj
d = json.loads(apj)

# get image data
img = zlib.decompress(base64.b64decode(d['image']))
img_len = len(img)

def decode_key(ktype, key):
    ktype += "_KEYV1:"
    if not key.startswith(ktype):
        print("Invalid key type")
        sys.exit(1)
    return base64.b64decode(key[len(ktype):])

key = decode_key("PRIVATE", open(key_file, 'r').read())
if len(key) != key_len:
    print("Bad key length %u" % len(key))
    sys.exit(1)

offset = img.find(descriptor)
if offset == -1:
    print("No APP_DESCRIPTOR found")
    sys.exit(1)

offset += 8
desc_len = 92

flash1 = img[:offset]
flash2 = img[offset+desc_len:]
flash12 = flash1 + flash2

signature = monocypher.signature_sign(key, flash12)
if len(signature) != sig_len:
    print("Bad signature length %u should be %u" % (len(signature), sig_len))
    sys.exit(1)

# pack signature in 4 bytes length, 8 byte signature version and 64 byte
# signature. We have a signature version to allow for changes to signature
# system in the future
desc = struct.pack("<IQ64s", sig_len+8, sig_version, signature)
img = img[:(offset + 16)] + desc + img[(offset + desc_len):]

if len(img) != img_len:
    print("Error: Image length changed")
    sys.exit(1)

# we get the image let's make MD5 now- 
img_bkp = img
# apj and abin same address apj_file
imag_file_path = apj_file.split("/")
j = imag_file_path[-1].split(".")
j[-1] = "abin"
x = f"{j[0]}.{j[-1]}"
print(x)
imag_file_path[-1] = x
print(i)
abin_path = ''
for i in range(len(imag_file_path)):
    if (i == len(imag_file_path)-1):
        abin_path += imag_file_path[i]
    else: 
        abin_path += imag_file_path[i] + "/"

print(f"abin_path {abin_path}")
# abin_path
# parse abin to get git id for now- 
git_id = abin_sign.read_first_line(abin_path)
print(git_id)
md5_hash = "MD5: "
md5_hash += abin_sign.md5_hash_of_image(img_bkp)
print(md5_hash)
print("--")#--
abin_sign.overwrite_file(abin_path, git_id, md5_hash, "--", img_bkp)

print(apj_file)
    # apj = open(apj_file, 'r').read()

print("Applying signature")

d["image"] = base64.b64encode(zlib.compress(img,9)).decode('utf-8')
d["signed_firmware"] = True

f = open(sys.argv[1], "w")
f.write(json.dumps(d, indent=4))
f.close()
print("Wrote %s" % apj_file)
