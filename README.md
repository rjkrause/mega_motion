Pybot
Unfortunately, it seems that the JJrobots project for the amazing SCARA arm has been canceled.
The original developer's website is unavailable, but I found a repository by techyg https://github.com/techyg/Pybot where the source codes for the original DEVIA board are stored.

I had soldering quality issues with this original board when I bought it. Almost all the connectors to the servos and stepper motors came loose due to the insufficient layer of tin from the board (the connector to the Lidar fell off first)

I recently found the entire kit including the board in the workshop, and since I also couldn't find the original control program, I first created a new controller to control the original DEVIA board and then replaced the entire original DEVIA board with an Arduino MEGA board with a RAMP 1.6 shield

This board has a different version of the control SW, the board communicates with the environment via the ESP32C3 - Mini module, where the web application is uploaded (the link to the control will be published later in another of my repositories)

Here are only the codes and documentation for the new board

3D model: https://sketchfab.com/3d-models/scara-robotic-arm-by-jjrobots-6db379cb0c064c2e8d0e7fd01469bf44

Printable files / STL information: All design files are still available: https://www.printables.com/model/39958-arduino-robotic-arm-open-source-python-control-app

