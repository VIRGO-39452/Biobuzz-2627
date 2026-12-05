# Virgo Robotics | 39452
## BioBuz 2026-2027

TODO: fix ALL opmodes

This is the official repository of the Virgo Robotics Team #39452, 
for the 2026–2027 FIRST Tech Challenge BioBuzz season.

## Team:
1. **Shubham Dhall - Mechanical Co-Captain**
2. **Shiven Mishra - Mechanical Co-Captain**
3. **Jivin Mazumder - Programing Co-Captain**
4. **Aadithya Thasma - Programing Co-Captain**
5. **Michael Malamud - Programing Co-Captain**
6. **Faiz Hussain - Business Captain**
7. **Kyle Hu - Business Captain**
8. Ray He - Business Member
9. Jason Yang - Business Member
8. Anuva Lagichetty - Mechanical Member
9. Devin Tushar Panchal - Mechanical Member
10. Krish Shah - Mechanical Member
11. Jhanavi Padala - Mechanical Member
12. Palaash Gupta - Mechanical Member
13. Ethan Mallik - Mechanical Member
14. Avani Pamnani - Mechanical Member
15. Krishay Patel - Mechanical Member
16. Marcus Perez - Mechanical Member

## Robot Information

This codebase is developed for Virgo Robotics Team #39452's 2026–2027 FTC robot, based on the **goBILDA FTC Starter Bot** design.

The robot uses a **tank drive drivetrain** and consists of four primary subsystems: the drivetrain, intake, shooter, and indexer. Its mechanisms are powered by goBILDA Yellow Jacket DC motors and servos, with a REV Robotics Control Hub handling robot control and communication.

### Subsystems

- **Drivetrain:** Uses a tank drive configuration with independently controlled left and right sides. This allows the robot to drive forward, reverse, and turn by varying the speed and direction of each side.

- **Intake:** Responsible for collecting game elements from the field and transferring them into the robot for processing.

- **Shooter:** Designed to launch game elements toward the scoring targets. Its motorized mechanism provides the power needed for consistent shots.

- **Indexer:** Moves game elements from the intake system into the shooter, helping control the feeding and launching process.

### Hardware & Electronics

- **Yellow Jacket Motors:** DC gear motors used to power the robot's drivetrain and motorized mechanisms.

- **Servos:** Used for mechanisms requiring controlled positional movement, such as moving, positioning, or actuating components.

- **REV Robotics Control Hub:** The robot's main control system. It runs the FTC robot code, communicates with the Driver Hub, and manages the connected motors, servos, and sensors.

- **12V NiMH Nested Battery:** Supplies electrical power to the robot's electronics and mechanisms.



---
# Original readme:

## TeamCode Module

Welcome!

This module, TeamCode, is the place where you will write/paste the code for your team's
robot controller App. This module is currently empty (a clean slate) but the
process for adding OpModes is straightforward.

## Creating your own OpModes

The easiest way to create your own OpMode is to copy a Sample OpMode and make it your own.

Sample opmodes exist in the FtcRobotController module.
To locate these samples, find the FtcRobotController module in the "Project/Android" tab.

Expand the following tree elements:
 FtcRobotController/java/org.firstinspires.ftc.robotcontroller/external/samples

### Naming of Samples

To gain a better understanding of how the samples are organized, and how to interpret the
naming system, it will help to understand the conventions that were used during their creation.

These conventions are described (in detail) in the sample_conventions.md file in this folder.

To summarize: A range of different samples classes will reside in the java/external/samples.
The class names will follow a naming convention which indicates the purpose of each class.
The prefix of the name will be one of the following:

Basic:  	This is a minimally functional OpMode used to illustrate the skeleton/structure
            of a particular style of OpMode.  These are bare bones examples.

Sensor:    	This is a Sample OpMode that shows how to use a specific sensor.
            It is not intended to drive a functioning robot, it is simply showing the minimal code
            required to read and display the sensor values.

Robot:	    This is a Sample OpMode that assumes a simple two-motor (differential) drive base.
            It may be used to provide a common baseline driving OpMode, or
            to demonstrate how a particular sensor or concept can be used to navigate.

Concept:	This is a sample OpMode that illustrates performing a specific function or concept.
            These may be complex, but their operation should be explained clearly in the comments,
            or the comments should reference an external doc, guide or tutorial.
            Each OpMode should try to only demonstrate a single concept so they are easy to
            locate based on their name.  These OpModes may not produce a drivable robot.

After the prefix, other conventions will apply:

* Sensor class names are constructed as:    Sensor - Company - Type
* Robot class names are constructed as:     Robot - Mode - Action - OpModetype
* Concept class names are constructed as:   Concept - Topic - OpModetype

Once you are familiar with the range of samples available, you can choose one to be the
basis for your own robot.  In all cases, the desired sample(s) needs to be copied into
your TeamCode module to be used.

This is done inside Android Studio directly, using the following steps:

 1) Locate the desired sample class in the Project/Android tree.

 2) Right click on the sample class and select "Copy"

 3) Expand the  TeamCode/java folder

 4) Right click on the org.firstinspires.ftc.teamcode folder and select "Paste"

 5) You will be prompted for a class name for the copy.
    Choose something meaningful based on the purpose of this class.
    Start with a capital letter, and remember that there may be more similar classes later.

Once your copy has been created, you should prepare it for use on your robot.
This is done by adjusting the OpMode's name, and enabling it to be displayed on the
Driver Station's OpMode list.

Each OpMode sample class begins with several lines of code like the ones shown below:

```
 @TeleOp(name="Template: Linear OpMode", group="Linear Opmode")
 @Disabled
```

The name that will appear on the driver station's "opmode list" is defined by the code:
 ``name="Template: Linear OpMode"``
You can change what appears between the quotes to better describe your opmode.
The "group=" portion of the code can be used to help organize your list of OpModes.

As shown, the current OpMode will NOT appear on the driver station's OpMode list because of the
  ``@Disabled`` annotation which has been included.
This line can simply be deleted , or commented out, to make the OpMode visible.



## ADVANCED Multi-Team App management:  Cloning the TeamCode Module

In some situations, you have multiple teams in your club and you want them to all share
a common code organization, with each being able to *see* the others code but each having
their own team module with their own code that they maintain themselves.

In this situation, you might wish to clone the TeamCode module, once for each of these teams.
Each of the clones would then appear along side each other in the Android Studio module list,
together with the FtcRobotController module (and the original TeamCode module).

Selective Team phones can then be programmed by selecting the desired Module from the pulldown list
prior to clicking to the green Run arrow.

Warning:  This is not for the inexperienced Software developer.
You will need to be comfortable with File manipulations and managing Android Studio Modules.
These changes are performed OUTSIDE of Android Studios, so close Android Studios before you do this.
 
Also.. Make a full project backup before you start this :)

To clone TeamCode, do the following:

Note: Some names start with "Team" and others start with "team".  This is intentional.

1)  Using your operating system file management tools, copy the whole "TeamCode"
    folder to a sibling folder with a corresponding new name, eg: "Team0417".

2)  In the new Team0417 folder, delete the TeamCode.iml file.

3)  the new Team0417 folder, rename the "src/main/java/org/firstinspires/ftc/teamcode" folder
    to a matching name with a lowercase 'team' eg:  "team0417".

4)  In the new Team0417/src/main folder, edit the "AndroidManifest.xml" file, change the line that contains
         package="org.firstinspires.ftc.teamcode"
    to be
         package="org.firstinspires.ftc.team0417"

5)  Add:    include ':Team0417' to the "/settings.gradle" file.
    
6)  Open up Android Studios and clean out any old files by using the menu to "Build/Clean Project""