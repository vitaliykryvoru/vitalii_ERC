# vitalii_ERC

- **Vitalii**
- **ERC**
- **robot**
  
```
── vitalii_ERC
    ├── README.md
    ├── robot_description
    │   ├── CMakeLists.txt
    │   ├── launch
    │   │   └── display.launch.py
    │   ├── package.xml
    │   ├── rviz
    │   └── urdf
    │       └── robot.urdf
    ├── session1
    │   ├── robot_startup.sh
    │   └── team_info.txt
    ├── session2
    │   ├── robot_rviz.sh
    │   └── robot.urdf
    └── session3
        ├── launch
        │   └── display.launch.py
        ├── robot_arcade
        │   ├── assets
        │   │   └── upc_logo.png
        │   ├── constants.py
        │   ├── game.py
        │   ├── __init__.py
        │   ├── __pycache__
        │   │   ├── constants.cpython-310.pyc
        │   │   ├── game.cpython-310.pyc
        │   │   ├── __init__.cpython-310.pyc
        │   │   └── sensors.cpython-310.pyc
        │   └── sensors.py
        ├── robot_brain.py
        └── urdf

```



# Session 1 - Get Familiar with the Tools 

# Session 1 – Report

## 1. Main Tools Used During This Session

Terminal – I used it to write and execute commands in Ubuntu. It helps me create files, folders and run scripts.

Git – A tool used to save changes in my project and track my progress.

GitHub – An online platform where I upload and store my project.

## 2. Command Cheat Sheet – Exercise 1.1

**mkdir** – Creates a new directory.

Example: `mkdir project`

**cd** – Changes the current directory.

Example: `cd project`

**pwd** – Shows the full path of the current directory.

Example: `pwd`

**ls** – Lists files and folders.

Example: `ls`

**touch** – Creates a new empty file.

Example: `touch mission.txt`

**ls -l** – Shows detailed information about files and folders.

Example: `ls -l`

**echo** – Writes text into a file.

Example: `echo "Explore the environment" > mission.txt`

**cat** – Shows the contents of a file in the terminal.

Example: `cat mission.txt`

**cp** – Copies a file or directory.

Example: `cp mission.txt copy.txt`

**mv** – Moves or renames a file or directory.

Example: `mv mission.txt new_mission.txt`

**mkdir -p** – Creates directories, including parent directories if they do not exist.

Example: `mkdir -p project/session1/files`

**rm** – Deletes a file permanently.

Example: `rm mission.txt`

**rm -r** – Deletes a directory and all its contents.

Example: `rm -r project`

## 3. Commands Used in Exercise 1.2 (Parts A, B and C)

**mkdir -p** – Creates folders and subfolders.

**cd** – Moves between directories.

**touch** – Creates a new empty file.

**echo** – Writes text into a file.

**nano** – Opens a text editor in the terminal to edit files.

**mv** – Moves or renames files.

**find** – Searches for files and directories.

**ls** – Shows files and folders.

**ls -l** – Shows more information about files.

## 4. What Does My Bash Script Do?

A Bash script is used to automate commands in the terminal. Instead of writing every command separately, I put all commands inside one script.

When I enter the name of my script in the terminal, it executes all the commands that I wrote inside it. This makes the work faster and easier.

Screenshot of the script output:

<img width="2442" height="940" alt="image" src="https://github.com/user-attachments/assets/d3855ee7-d701-47a4-9e98-f07d4b47c060" />


## 5. Difference Between Git and GitHub

Git is a tool that tracks changes in files and saves different versions of a project on my computer.

GitHub is an online platform where I can upload my Git projects and share them with other people.

## 6. Main Git Commands Used to Upload Session 1 to GitHub

**git clone** – Downloads a repository from GitHub to my computer.

Example: `git clone git@github.com:username/repository.git`

**git status** – Shows which files have been changed or added.

Example: `git status`

**git add .** – Adds all changed files for the next commit.

Example: `git add .`

**git commit** – Saves the changes with a short message.

Example: `git commit -m "Complete Session 1"`

**git push** – Uploads my changes to GitHub.

Example: `git push origin main`
# Session 2 - Shape Your Robot in Simulation

## 1. What is URDF?

URDF is a file used in ROS 2 to describe a robot. It is written in XML. In this file we can describe the robot parts, their shapes, sizes and positions. I used URDF to create my robot model.

## 2. What are Links and Joints?

A **link** is one part of a robot. For example, the robot body or its wheels. Each link has its own shape and size.

A **joint** connects two links together. It defines how the parts are connected and if they can move.

There are different types of joints. In my robot I use fixed joints, which do not allow movement, and continuous joints, which allow wheels to rotate.

<img width="2462" height="1540" alt="image" src="https://github.com/user-attachments/assets/4e27e3c0-14d9-4cc6-a6d2-7de41f0996ac" />

# Session 3 - Build the Foundations of Your Robot
To be completed.
# Session 4 - Bring Your Robot to Life
To be completed.
# Session 5 - Connect the Mind of Your Robot
To be completed.
# Session 6 - Bring Intelligence to Your Robot
To be completed.
# Project
not defined yet
