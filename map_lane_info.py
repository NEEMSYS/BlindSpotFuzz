import sys
from modules.map.proto import map_pb2
from modules.map.proto import map_lane_pb2

def load_map(filename):
    with open(filename, 'rb') as f:
        map_data = map_pb2.Map()
        map_data.ParseFromString(f.read())
        return map_data

def print_lane_info(map_data):
    for lane in map_data.lane:
        print(f"Lane ID: {lane.id.id}")
        if lane.predecessor_id:
            print(f"  Predecessor Lane IDs: {[pred.id for pred in lane.predecessor_id]}")
        if lane.successor_id:
            print(f"  Successor Lane IDs: {[succ.id for succ in lane.successor_id]}")

if __name__ == "__main__":
    map_file = sys.argv[1] if len(sys.argv) > 1 else 'borregas_ave.bin'
    map_data = load_map(map_file)
    print_lane_info(map_data)
