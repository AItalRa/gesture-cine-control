import argparse
import csv
import struct
import os
import sys

class BlackboxParser:
    def __init__(self, file_path):
        self.file_path = file_path
        self.metadata = {}
        self.field_groups = {}
        self.data_offset = 0
        self.field_definitions = []
        self.data = []

    def parse(self):
        self._parse_header()
        self._parse_binary_data()

    def _parse_header(self):
        try:
            with open(self.file_path, 'rb') as f:
                lines = f.readlines()
                
                # Identify header end and parse text
                header_lines = []
                for line in lines:
                    if line.startswith(b'H '):
                        header_lines.append(line.decode('utf-8', errors='replace').strip())
                    else:
                        break
                
                # Find the actual byte offset where data begins
                f.seek(0)
                while True:
                    pos = f.tell()
                    line = f.readline()
                    if not line or not line.startswith(b'H '):
                        self.data_offset = pos
                        break
                
                for line in header_lines:
                    if line.startswith('Field '):
                        self._parse_field_line(line)
                    else:
                        parts = line.split(':', 1)
                        if len(parts) == 2:
                            self.metadata[parts[0].strip()] = parts[1].strip()
                        elif len(parts) >= 2:
                            parts_space = line.split(' ')
                            if len(parts_space) >= 2:
                                self.metadata[" ".join(parts_space[:2])] = parts_space[2] if len(parts_space) > 2 else ""
        except Exception as e:
            raise Exception(f"Header parsing error: {e}")

    def _parse_field_line(self, line):
        parts = line[5:].split(':', 1)
        if len(parts) < 2:
            return
        
        prop_part = parts[0].strip()
        val_part = parts[1].strip()
        prop_segments = prop_part.split(' ')
        if len(prop_segments) < 3:
            return
            
        group_id = prop_segments[1]
        property_name = " ".join(prop_segments[2:])
        
        if group_id not in self.field_groups:
            self.field_groups[group_id] = {
                'names': [], 'signed': [], 'predictor': [], 'encoding': [], 'sizes': []
            }
        
        group = self.field_groups[group_id]
        
        if property_name == 'name':
            group['names'] = val_part.split(',')
            # Heuristic field sizes based on common Blackbox types
            group['sizes'] = []
            for name in group['names']:
                if any(s in name for s in ['rcCommand', 'setpoint', 'vbatLatest', 'amperageLatest', 'motor', 'eRPM']):
                    group['sizes'].append(2 if 'motor' not in name else 1)
                elif any(s in name for s in ['gyroADC', 'accSmooth', 'imuQuaternion']):
                    group['sizes'].append(4)
                elif 'time' in name:
                    group['sizes'].append(8)
                else:
                    group['sizes'].append(4)
        elif property_name == 'signed':
            group['signed'] = [v.strip() == '1' for v in val_part.split(',')]
        elif property_name == 'predictor':
            group['predictor'] = [float(v) for v in val_part.split(',')]
        elif property_name == 'encoding':
            group['encoding'] = [int(v) for v in val_part.split(',')]

    def _get_struct_fmt(self, size, signed):
        if size == 8: return '<d'
        if size == 4: return '<f'
        if size == 2: return '<h' if signed else '<H'
        if size == 1: return '<b' if signed else '<B'
        return '<f'

    def _parse_binary_data(self):
        self.field_definitions = []
        for group in self.field_groups.values():
            for i in range(len(group['names'])):
                self.field_definitions.append({
                    'name': group['names'][i],
                    'signed': group['signed'][i] if i < len(group['signed']) else False,
                    'predictor': group['predictor'][i] if i < len(group['predictor']) else 0.0,
                    'encoding': group['encoding'][i] if i < len(group['encoding']) else 1,
                    'size': group['sizes'][i]
                })

        if not self.field_definitions:
            return

        try:
            with open(self.file_path, 'rb') as f:
                f.seek(self.data_offset)
                last_values = {fd['name']: 0.0 for fd in self.field_definitions}
                packet_size = sum(fd['size'] for fd in self.field_definitions)
                
                while True:
                    chunk = f.read(packet_size)
                    if not chunk or len(chunk) < packet_size:
                        break
                    
                    row = {}
                    current_pos = 0
                    for fd in self.field_definitions:
                        fmt = self._get_struct_fmt(fd['size'], fd['signed'])
                        try:
                            raw_val = struct.unpack(fmt, chunk[current_pos:current_pos+fd['size']])[0]
                            # Handle delta encoding (type 0)
                            if fd['encoding'] == 0:
                                val = last_values[fd['name']] + raw_val + fd['predictor']
                            else:
                                val = raw_val
                            row[fd['name']] = val
                            last_values[fd['name']] = val
                        except:
                            row[fd['name']] = 0
                        current_pos += fd['size']
                    self.data.append(row)
        except Exception as e:
            print(f"Error parsing data: {e}")

    def save_csv(self, output_path):
        if not self.data:
            print("No data found to save.")
            return
        try:
            with open(output_path, 'w', newline='') as csvfile:
                writer = csv.writer(csvfile)
                writer.writerow(["# Blackbox Metadata"])
                for k, v in self.metadata.items():
                    writer.writerow([f"# {k}: {v}"])
                writer.writerow([])
                writer.writerow(self.data[0].keys())
                for row in self.data:
                    writer.writerow(row.values())
            print(f"Successfully wrote {len(self.data)} rows to {output_path}")
        except Exception as e:
            print(f"Error writing CSV: {e}")

def main():
    parser = argparse.ArgumentParser(description='Parse Betaflight Blackbox .bbl files.')
    parser.add_argument('input_file', help='The .bbl file to parse')
    parser.add_argument('-o', '--output', required=True, help='The output CSV file')
    args = parser.parse_args()

    if not os.path.exists(args.input_file):
        print(f"Error: File {args.input_file} not found.")
        sys.exit(1)

    bp = BlackboxParser(args.input_file)
    print(f"Parsing {args.input_file}...")
    bp.parse()
    bp.save_csv(args.output)

if __name__ == '__main__':
    main()
