import matlab.engine

print("Starting MATLAB...")
eng = matlab.engine.start_matlab()

print("Connected to MATLAB!")
print("MATLAB Version:", eng.version())

print("\nChecking Simulink...")
print(eng.eval("ver('simulink')"))

eng.quit()
print("\nMATLAB disconnected.")