# Advanced Control Systems Flight Stack
Code developed for ACSL by Giri Mugundan Kumar for the purpose of running autonomous control systems using the PX4-Autopilot and ROS2.

# Commands to run
To run the code you first need superuser control of your flight computer. Run:

```
sudo su
```

> **Note:** Input your password. If you are using the ODroid M1S as described. It is 'odroid'

Setup the bash environment and source ros2 setup and local setup by running:

```
./setup_flight.sh
```

> **Note:** If the script is not executable please make it executable by running 
```
> chmod +x setup_flight.sh
```

Once that is done. You can run the flight stack using the command
```
ro2 run acsl_flight start
```
