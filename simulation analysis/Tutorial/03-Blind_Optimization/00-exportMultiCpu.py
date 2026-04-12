import os
import subprocess
from multiprocessing import Pool, cpu_count

# Source and destination directories
src_dir = os.path.join(os.path.dirname(__file__), os.path.expanduser('~/Documents/FLoRaSat_v4_ult_6.3/simulations/KiWanGen1/results'))
dst_dir = os.path.dirname(__file__)

def export_file(filename):
    """Export a single file using opp_scavetool"""
    src_file = os.path.join(src_dir, filename)
    if not os.path.isfile(src_file) or filename.endswith('.vci') or filename.endswith('.out'):
        return None
    
    # Remove extension and create output filename
    name_without_ext = os.path.splitext(filename)[0]
    file_ext = os.path.splitext(filename)[1]
    if file_ext == '.sca':
        out_csv = os.path.join(dst_dir, f'{name_without_ext}_scalar.csv')
    elif file_ext == '.vec':
        out_csv = os.path.join(dst_dir, f'{name_without_ext}_vector.csv')
    else:
        out_csv = os.path.join(dst_dir, f'{name_without_ext}.csv')
    
    cmd = [
        'opp_scavetool', 'export',
        '-F', 'CSV-R',
        '-o', out_csv,
        src_file
    ]
    
    try:
        subprocess.run(cmd, check=True, capture_output=True)
        return f"Exported {filename} to {out_csv}"
    except subprocess.CalledProcessError as e:
        return f"Error exporting {filename}: {e}"

if __name__ == '__main__':
    # Get list of files to process
    files_to_export = [f for f in os.listdir(src_dir) 
                      if os.path.isfile(os.path.join(src_dir, f)) 
                      and not (f.endswith('.vci') or f.endswith('.out'))]
    
    print(f"Exporting {len(files_to_export)} files using {cpu_count()} CPU cores...")
    
    # Use multiprocessing to export files in parallel
    with Pool(processes=cpu_count()) as pool:
        results = pool.map(export_file, files_to_export)
    
    # Print results
    for result in results:
        if result:
            print(result)
    
    print("All exports completed.")
