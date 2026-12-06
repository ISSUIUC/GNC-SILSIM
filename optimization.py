import re
import subprocess 
import pandas as pd 
import numpy as np 

SYSTEM = "Windows"  # CHANGE THIS BASED ON THE SYSTEM 
#SYSTEM = "MAC"

def run_test_EKF(): # This will compile the C++ code and run a sim. 
    if SYSTEM == "Windows":
        subprocess.run(["automated_NIS_runner.bat"], shell=True)
    elif SYSTEM == "Linux" or SYSTEM == "MAC":
        subprocess.run(["bash", "automated_NIS_runner.sh"], shell=True)
    else: 
        print("TEST EKF RUNNING FAILED")
        return 

def get_new_NIS(): # THIS RUNS A SIM AND OUTPUTS THE NIS VALUES 
    run_test_EKF()
    vals = pd.read_csv("output/results.csv")["NIS"].to_numpy()
    print("NIS UPDATED")
    return vals


def set_sigma_accel_rms(header_path, new_value): # THIS WILL UPDATE THE ekf.h FILE WITH THE NEW RMS VALUE
    with open(header_path, "r", encoding="utf-8") as f:
        content = f.read()

    pattern = r"(float\s+sigma_accel_RMS\s*=\s*)[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?f?(\s*;)" # regex pattern to match the line with sigma_accel_RMS

    updated_content, count = re.subn(pattern,rf"\g<1>{new_value}f\g<2>",content,count=1)

    if count == 0:
        print("COULDNT FIND ACCEL_RMS IN HEADER FILE")
        return 

    with open(header_path, "w", encoding="utf-8") as f:
        f.write(updated_content)



def optimization(): # you want to implement the optimization here 
    pass

if __name__ == "__main__":
    initial_sigma_accel_rms_guess = 0.2
    set_sigma_accel_rms("gnc/ekf.h", initial_sigma_accel_rms_guess)


    optimization()

