import sys
import hashlib
from subprocess import check_output, CalledProcessError

def md5_hash_of_image(image):
    hash_md5 = hashlib.md5(image).hexdigest()
    return hash_md5

def overwrite_file(filename, data1, data2, data3, data4):
    # Open the file in binary write mode
    with open(filename, 'wb') as file:
        # Write the first three data elements as bytes, properly encoded
        file.write(data1.encode('utf-8') + b'\n')
        file.write(data2.encode('utf-8') + b'\n')
        file.write(data3.encode('utf-8') + b'\n')
        # Write the fourth data element directly since it's already in bytes
        file.write(data4)

def read_first_line(filename):
    with open(filename, 'rb') as file:  # Open in binary mode
        first_line = file.readline().strip()  # Read the first line
        
        try:
            # Try to decode the line to utf-8
            first_line = first_line.decode('utf-8')
        except UnicodeDecodeError:
            # If decoding fails, handle the error (e.g., by returning a default message or logging the error)
            return "Error decoding the first line."
    return first_line