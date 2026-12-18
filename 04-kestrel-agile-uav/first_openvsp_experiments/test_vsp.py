import os
import subprocess

script_filename = "hello_vsp.vspscript"
vsp3_filename = "test_output.vsp3"

if os.path.exists(vsp3_filename):
    os.remove(vsp3_filename)

vsp_script_content = """
void main()
{
    Print("--- OpenVSP Internal Script Started ---");
    VSPRenew();
    
    // Add a simple geometry component using C++ style comment syntax
    AddGeom( "WING" );
    
    // Fix: Added the integer '0' as the second parameter required by your OpenVSP version
    WriteVSPFile( "test_output.vsp3", 0 ); 
    
    Print("--- OpenVSP Internal Script Finished ---");
}
"""

with open(script_filename, "w") as f:
    f.write(vsp_script_content)

print("Python: Created the updated OpenVSP command script.")
print("Python: Launching OpenVSP...")

result = subprocess.run(["vsp", "-script", script_filename], capture_output=True, text=True)

print("\n--- OpenVSP Output Window ---")
print(result.stdout)
print(result.stderr)
print("-----------------------------\n")

if os.path.exists(vsp3_filename):
    print("TEST PASSED: Python successfully forced OpenVSP to generate 'test_output.vsp3'!")
else:
    print("TEST FAILED: Check the syntax errors above.")
