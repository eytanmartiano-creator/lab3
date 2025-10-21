#
#  ISC License
#
#  Copyright (c) 2021, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
#
#  Permission to use, copy, modify, and/or distribute this software for any
#  purpose with or without fee is hereby granted, provided that the above
#  copyright notice and this permission notice appear in all copies.
#
#  THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
#  WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
#  MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
#  ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
#  WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
#  ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
#  OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
#

import itertools

import numpy as np
from Basilisk.architecture import messaging
from Basilisk.fswAlgorithms import (
    attTrackingError,
    inertial3D,
    locationPointing,
    mrpFeedback,
    rwMotorTorque,
    spacecraftReconfig,
    tamComm,
    mtbMomentumManagement
)
from Basilisk.utilities import fswSetupThrusters
from Basilisk.utilities import macros as mc


class BSKFswModels:
    """Defines the FSW class"""
    def __init__(self, SimBase, fswRate, spacecraftIndex):
        # define empty class variables
        self.spacecraftIndex = spacecraftIndex
        self.decayTime = None
        self.xi = None
        self.modeRequest = "standby"
        self.stationKeeping = "OFF"

        self.vcMsg = None
        self.fswRwConfigMsg = None
        self.fswThrusterConfigMsg = None
        self.cmdTorqueMsg = None
        self.cmdTorqueDirectMsg = None
        self.attRefMsg = None
        self.attGuidMsg = None
        self.cmdRwMotorMsg = None

        # Define process name and default time-step for all FSW tasks defined later on
        self.processName = SimBase.FSWProcessName[spacecraftIndex]
        self.processTasksTimeStep = mc.sec2nano(fswRate)

        # Create tasks
        SimBase.fswProc[spacecraftIndex].addTask(SimBase.CreateNewTask("inertialPointTask" + str(spacecraftIndex),
                                                                       self.processTasksTimeStep), 20)
        SimBase.fswProc[spacecraftIndex].addTask(SimBase.CreateNewTask("sunPointTask" + str(spacecraftIndex),
                                                                       self.processTasksTimeStep), 20)
        SimBase.fswProc[spacecraftIndex].addTask(SimBase.CreateNewTask("locPointTask" + str(spacecraftIndex),
                                                                       self.processTasksTimeStep), 20)
        SimBase.fswProc[spacecraftIndex].addTask(SimBase.CreateNewTask("spacecraftReconfigTask" + str(spacecraftIndex),
                                                                       self.processTasksTimeStep), 15)
        SimBase.fswProc[spacecraftIndex].addTask(SimBase.CreateNewTask("trackingErrorTask" + str(spacecraftIndex),
                                                                       self.processTasksTimeStep), 10)
        SimBase.fswProc[spacecraftIndex].addTask(SimBase.CreateNewTask("mrpFeedbackRWsTask" + str(spacecraftIndex),
                                                                       self.processTasksTimeStep), 5)

#        SimBase.fswProc[spacecraftIndex].addTask(SimBase.CreateNewTask("inertialPointTask" + str(spacecraftIndex),
#                                                                       self.processTasksTimeStep), 20)
#        SimBase.fswProc[spacecraftIndex].addTask(SimBase.CreateNewTask("Charging" + str(spacecraftIndex),
#                                                                       self.processTasksTimeStep), 20)
#        SimBase.fswProc[spacecraftIndex].addTask(SimBase.CreateNewTask("DataTransferTask" + str(spacecraftIndex),
#                                                                       self.processTasksTimeStep), 20)
#        SimBase.fswProc[spacecraftIndex].addTask(SimBase.CreateNewTask("spacecraftReconfigTask" + str(spacecraftIndex),
#                                                                       self.processTasksTimeStep), 15)
#        SimBase.fswProc[spacecraftIndex].addTask(SimBase.CreateNewTask("GnssR" + str(spacecraftIndex),
#                                                                       self.processTasksTimeStep), 10)

        # Create module data and module wraps
        self.inertial3DPoint = inertial3D.inertial3D()
        self.inertial3DPoint.ModelTag = "inertial3D"

        self.sunPoint = locationPointing.locationPointing()
        self.sunPoint.ModelTag = "sunPoint"

        self.locPoint = locationPointing.locationPointing()
        self.locPoint.ModelTag = "locPoint"

        self.spacecraftReconfig = spacecraftReconfig.spacecraftReconfig()
        self.spacecraftReconfig.ModelTag = "spacecraftReconfig"

        self.trackingError = attTrackingError.attTrackingError()
        self.trackingError.ModelTag = "trackingError"

        self.mrpFeedbackRWs = mrpFeedback.mrpFeedback()
        self.mrpFeedbackRWs.ModelTag = "mrpFeedbackRWs"

        self.rwMotorTorque = rwMotorTorque.rwMotorTorque()
        self.rwMotorTorque.ModelTag = "rwMotorTorque"

        self.tamComm = tamComm.tamComm()
        self.tamComm.ModelTag = "tamComm"

        self.mtbMomentumManagement = mtbMomentumManagement.mtbMomentumManagement()
        self.mtbMomentumManagement.ModelTag = "mtbMomentumManagement"

        # create the FSW module gateway messages
        self.setupGatewayMsgs(SimBase)

        # Initialize all modules
        self.InitAllFSWObjects(SimBase)

        # Assign initialized modules to tasks
        SimBase.AddModelToTask("inertialPointTask" + str(spacecraftIndex), self.inertial3DPoint, 10)

        SimBase.AddModelToTask("sunPointTask" + str(spacecraftIndex), self.sunPoint, 10)

        SimBase.AddModelToTask("locPointTask" + str(spacecraftIndex), self.locPoint, 10)

        SimBase.AddModelToTask("spacecraftReconfigTask" + str(spacecraftIndex), self.spacecraftReconfig, 10)

        SimBase.AddModelToTask("trackingErrorTask" + str(spacecraftIndex), self.trackingError, 9)

        SimBase.AddModelToTask("mrpFeedbackRWsTask" + str(spacecraftIndex), self.mrpFeedbackRWs, 7)
        SimBase.AddModelToTask("mrpFeedbackRWsTask" + str(spacecraftIndex), self.rwMotorTorque, 6)

#        SimBase.AddModelToTask("tamCommTask" + str(spacecraftIndex), self.tamComm, 5)

#        SimBase.AddModelToTask("mtbMomentumManagementTask" + str(spacecraftIndex), self.mtbMomentumManagement, 5)

        # Create events to be called for triggering GN&C maneuvers
        SimBase.fswProc[spacecraftIndex].disableAllTasks()

        # The standby event should not be active while the station keeping mode is also active. Standby mode disables
        # attitude control and therefore the attitude cannot be corrected for orbital correction burns.
        SimBase.createNewEvent(
            "initiateStandby_" + str(spacecraftIndex),
            self.processTasksTimeStep,
            True,
            conditionFunction=lambda self: (
                self.FSWModels[spacecraftIndex].modeRequest == "standby"
            ),
            actionFunction=lambda self: (
                self.fswProc[spacecraftIndex].disableAllTasks(),
                self.FSWModels[spacecraftIndex].zeroGateWayMsgs(),
                self.setAllButCurrentEventActivity(
                    f"initiateStandby_{spacecraftIndex}", True, useIndex=True
                ),
            ),
        )

        SimBase.createNewEvent(
            "initiateInertialPointing_" + str(spacecraftIndex),
            self.processTasksTimeStep,
            True,
            conditionFunction=lambda self: (
                self.FSWModels[spacecraftIndex].modeRequest == "inertialPointing"
            ),
            actionFunction=lambda self: (
                self.fswProc[spacecraftIndex].disableAllTasks(),
                self.FSWModels[spacecraftIndex].zeroGateWayMsgs(),
                self.enableTask(f"inertialPointTask{spacecraftIndex}"),
                self.enableTask(f"trackingErrorTask{spacecraftIndex}"),
                self.enableTask(f"mrpFeedbackRWsTask{spacecraftIndex}"),
                self.setAllButCurrentEventActivity(
                    f"initiateInertialPointing_{spacecraftIndex}", True, useIndex=True
                ),
            ),
        )

        SimBase.createNewEvent(
            "initiateSunPointing_" + str(spacecraftIndex),
            self.processTasksTimeStep,
            True,
            conditionFunction=lambda self: (
                self.FSWModels[spacecraftIndex].modeRequest == "sunPointing"
            ),
            actionFunction=lambda self: (
                self.fswProc[spacecraftIndex].disableAllTasks(),
                self.FSWModels[spacecraftIndex].zeroGateWayMsgs(),
                self.enableTask(f"sunPointTask{spacecraftIndex}"),
                self.enableTask(f"trackingErrorTask{spacecraftIndex}"),
                self.enableTask(f"mrpFeedbackRWsTask{spacecraftIndex}"),
                self.setAllButCurrentEventActivity(
                    f"initiateSunPointing_{spacecraftIndex}", True, useIndex=True
                ),
            ),
        )

        SimBase.createNewEvent(
            "initiateLocationPointing_" + str(spacecraftIndex),
            self.processTasksTimeStep,
            True,
            conditionFunction=lambda self: (
                self.FSWModels[spacecraftIndex].modeRequest == "locationPointing"
            ),
            actionFunction=lambda self: (
                self.fswProc[spacecraftIndex].disableAllTasks(),
                self.FSWModels[spacecraftIndex].zeroGateWayMsgs(),
                self.enableTask(f"locPointTask{spacecraftIndex}"),
                self.enableTask(f"trackingErrorTask{spacecraftIndex}"),
                self.enableTask(f"mrpFeedbackRWsTask{spacecraftIndex}"),
                self.setAllButCurrentEventActivity(
                    f"initiateLocationPointing_{spacecraftIndex}", True, useIndex=True
                ),
            ),
        )

        SimBase.createNewEvent(
            "initiateStationKeeping_" + str(spacecraftIndex),
            self.processTasksTimeStep,
            True,
            conditionFunction=lambda self: (
                self.FSWModels[spacecraftIndex].stationKeeping == "ON"
            ),
            actionFunction=lambda self: (
                self.enableTask(f"spacecraftReconfigTask{spacecraftIndex}"),
                self.setEventActivity(f"stopStationKeeping_{spacecraftIndex}", True),
            ),
        )
        SimBase.createNewEvent(
            "stopStationKeeping_" + str(spacecraftIndex),
            self.processTasksTimeStep,
            True,
            conditionFunction=lambda self: (
                self.FSWModels[spacecraftIndex].stationKeeping == "OFF"
            ),
            actionFunction=lambda self: (
                self.disableTask(f"spacecraftReconfigTask{spacecraftIndex}"),
                self.setEventActivity(
                    f"initiateStationKeeping_{spacecraftIndex}", True
                ),
            ),
        )

    # ------------------------------------------------------------------------------------------- #
    # These are module-initialization methods
    def SetInertial3DPointGuidance(self):
        """
        Defines the inertial pointing guidance module.
        """
        self.inertial3DPoint.sigma_R0N = [0.1, 0.2, -0.3]
        messaging.AttRefMsg_C_addAuthor(self.inertial3DPoint.attRefOutMsg, self.attRefMsg)

    def SetSunPointGuidance(self, SimBase):
        """
        Defines the Sun pointing guidance module.
        """
        self.sunPoint.pHat_B = SimBase.DynModels[self.spacecraftIndex].solarPanelAxis
        self.sunPoint.scAttInMsg.subscribeTo(SimBase.DynModels[self.spacecraftIndex].simpleNavObject.attOutMsg)
        self.sunPoint.scTransInMsg.subscribeTo(SimBase.DynModels[self.spacecraftIndex].simpleNavObject.transOutMsg)
        self.sunPoint.celBodyInMsg.subscribeTo(SimBase.EnvModel.ephemObject.ephemOutMsgs[SimBase.EnvModel.gravBodyList.index('sun')])
        messaging.AttRefMsg_C_addAuthor(self.sunPoint.attRefOutMsg, self.attRefMsg)

    def SetLocationPointGuidance(self, SimBase):
        """
        Defines the Earth location pointing guidance module.
        """
        self.locPoint.pHat_B = [1, 0, 0]
        self.locPoint.scAttInMsg.subscribeTo(SimBase.DynModels[self.spacecraftIndex].simpleNavObject.attOutMsg)
        self.locPoint.scTransInMsg.subscribeTo(SimBase.DynModels[self.spacecraftIndex].simpleNavObject.transOutMsg)
        self.locPoint.locationInMsg.subscribeTo(SimBase.EnvModel.groundStationSval.currentGroundStateOutMsg)
        messaging.AttRefMsg_C_addAuthor(self.locPoint.attRefOutMsg, self.attRefMsg)

    def SetSpacecraftOrbitReconfig(self, SimBase):
        """
        Defines the station keeping module.
        """
        self.spacecraftReconfig.deputyTransInMsg.subscribeTo(
            SimBase.DynModels[self.spacecraftIndex].simpleNavObject.transOutMsg)
        self.spacecraftReconfig.attRefInMsg.subscribeTo(self.attRefMsg)
        self.spacecraftReconfig.thrustConfigInMsg.subscribeTo(self.fswThrusterConfigMsg)
        self.spacecraftReconfig.vehicleConfigInMsg.subscribeTo(SimBase.DynModels[self.spacecraftIndex].simpleMassPropsObject.vehicleConfigOutMsg)
        self.spacecraftReconfig.mu = SimBase.EnvModel.mu  # [m^3/s^2]
        self.spacecraftReconfig.attControlTime = 400  # [s]
        messaging.AttRefMsg_C_addAuthor(self.spacecraftReconfig.attRefOutMsg, self.attRefMsg)

        # connect a blank chief message
        chiefData = messaging.NavTransMsgPayload()
        chiefMsg = messaging.NavTransMsg().write(chiefData)
        self.spacecraftReconfig.chiefTransInMsg.subscribeTo(chiefMsg)

    def SetAttitudeTrackingError(self, SimBase):
        """
        Defines the module that converts a reference message into a guidance message.
        """
        self.trackingError.attNavInMsg.subscribeTo(
            SimBase.DynModels[self.spacecraftIndex].simpleNavObject.attOutMsg)
        self.trackingError.attRefInMsg.subscribeTo(self.attRefMsg)
        messaging.AttGuidMsg_C_addAuthor(self.trackingError.attGuidOutMsg, self.attGuidMsg)

    def SetMRPFeedbackRWA(self, SimBase):
        """
        Defines the control properties.
        """
        self.decayTime = 50
        self.xi = 0.9
        self.mrpFeedbackRWs.Ki = -1  # make value negative to turn off integral feedback
        self.mrpFeedbackRWs.P = 2 * np.max(SimBase.DynModels[self.spacecraftIndex].I_sc) / self.decayTime
        self.mrpFeedbackRWs.K = (self.mrpFeedbackRWs.P / self.xi) * \
                                    (self.mrpFeedbackRWs.P / self.xi) / np.max(
            SimBase.DynModels[self.spacecraftIndex].I_sc)
        self.mrpFeedbackRWs.integralLimit = 2. / self.mrpFeedbackRWs.Ki * 0.1

        self.mrpFeedbackRWs.vehConfigInMsg.subscribeTo(SimBase.DynModels[self.spacecraftIndex].simpleMassPropsObject.vehicleConfigOutMsg)
        self.mrpFeedbackRWs.rwSpeedsInMsg.subscribeTo(
            SimBase.DynModels[self.spacecraftIndex].rwStateEffector.rwSpeedOutMsg)
        self.mrpFeedbackRWs.rwParamsInMsg.subscribeTo(self.fswRwConfigMsg)
        self.mrpFeedbackRWs.guidInMsg.subscribeTo(self.attGuidMsg)

    def SetRWConfigMsg(self, SimBase):
        """
        Imports the RWs configuration information.
        """
        # Configure RW pyramid exactly as it is in the Dynamics (i.e. FSW with perfect knowledge)
        # the same msg is used here for both spacecraft
        self.fswRwConfigMsg = SimBase.DynModels[self.spacecraftIndex].rwFactory.getConfigMessage()

    def SetThrustersConfigMsg(self, SimBase):
        """
        Imports the thrusters configuration information.
        """
        fswSetupThrusters.clearSetup()
        for key, th in SimBase.DynModels[self.spacecraftIndex].thrusterFactory.thrusterList.items():
            loc_B_tmp = list(itertools.chain.from_iterable(th.thrLoc_B))
            dir_B_tmp = list(itertools.chain.from_iterable(th.thrDir_B))
            fswSetupThrusters.create(loc_B_tmp, dir_B_tmp, th.MaxThrust)
        self.fswThrusterConfigMsg = fswSetupThrusters.writeConfigMessage()

    def SetRWMotorTorque(self):
        """
        Defines the motor torque from the control law.
        """
        # Make the RW control all three body axes
        controlAxes_B = [1.0, 0.0, 0.0,
                         0.0, 1.0, 0.0,
                         0.0, 0.0, 1.0]

        self.rwMotorTorque.controlAxes_B = controlAxes_B
        self.rwMotorTorque.vehControlInMsg.subscribeTo(self.mrpFeedbackRWs.cmdTorqueOutMsg)
        self.rwMotorTorque.rwParamsInMsg.subscribeTo(self.fswRwConfigMsg)

    def setupTamComm(self, SimBase):
        """
        Defines the TAM communication module.
        """
        self.tamComm.dcm_BS = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        self.tamComm.tamInMsg.subscribeTo(SimBase.DynModels[self.spacecraftIndex].tam.tamDataOutMsg)
#        tamCommLog = self.tamComm.tamOutMsg.recorder(samplingTime) # TODO add logging if needed; Put to the right place

    def setupMtbMomentumManagement(self, SimBase):
        """
        Defines the MTB momentum management module.
        """
        self.mtbMomentumManagement.wheelSpeedBiases = [0.0, 0.0, 0.0, 0.0] # TODO is this feasible? confirm
        self.mtbMomentumManagement.cGain = 0.003 # TODO understand what this is

        self.mtbMomentumManagement.rwParamsInMsg.subscribeTo(self.fswRwConfigMsg)
        self.mtbMomentumManagement.mtbParamsInMsg.subscribeTo(self.mtbParamsInMsg)
        self.mtbMomentumManagement.tamSensorBodyInMsg.subscribeTo(self.tamComm.tamOutMsg)
        self.mtbMomentumManagement.rwSpeedsInMsg.subscribeTo(SimBase.DynModels[self.spacecraftIndex].rwStateEffector.rwSpeedOutMsg)
        self.mtbMomentumManagement.rwMotorTorqueInMsg.subscribeTo(self.rwMotorTorque.rwMotorTorqueOutMsg)

        SimBase.DynModels[self.spacecraftIndex].mtbEff.mtbParamsInMsg.subscribeTo(self.mtbParamsInMsg)
        SimBase.DynModels[self.spacecraftIndex].mtbEff.mtbCmdInMsg.subscribeTo(self.mtbMomentumManagement.mtbCmdOutMsg)
#        mtbDipoleCmdsLog = self.mtbMomentumManagement.mtbCmdOutMsg.recorder(samplingTime)

    # Global call to initialize every module
    def InitAllFSWObjects(self, SimBase):
        """
        Initializes all FSW objects.
        """
        self.SetInertial3DPointGuidance()
        self.SetSunPointGuidance(SimBase)
        self.SetLocationPointGuidance(SimBase)
        self.SetAttitudeTrackingError(SimBase)
        self.SetRWConfigMsg(SimBase)
        self.SetThrustersConfigMsg(SimBase)
        self.SetMRPFeedbackRWA(SimBase)
        self.SetSpacecraftOrbitReconfig(SimBase)
        self.SetRWMotorTorque()
        self.setupTamComm(SimBase)
        self.setupMtbMomentumManagement(SimBase)

    def setupGatewayMsgs(self, SimBase):
        """create C-wrapped gateway messages such that different modules can write to this message
        and provide a common input msg for down-stream modules"""
        self.attRefMsg = messaging.AttRefMsg_C()
        self.attGuidMsg = messaging.AttGuidMsg_C()
        # TODO move to the right place
        self.mtbConfigParams = messaging.MTBArrayConfigMsgPayload()
        self.mtbConfigParams.numMTB = 4 # TODO move to the right place
        # row major toque bar alignments # TODO move to the right place
        self.mtbConfigParams.GtMatrix_B = [
        1., 0., 0., 0.70710678,
        0., 1., 0., 0.70710678,
        0., 0., 1., 0.]
        maxDipole = 0.1
        self.mtbConfigParams.maxMtbDipoles = [maxDipole]*self.mtbConfigParams.numMTB

        self.mtbParamsInMsg = messaging.MTBArrayConfigMsg()

        self.zeroGateWayMsgs()

        # connect gateway FSW effector command msgs with the dynamics
        SimBase.DynModels[self.spacecraftIndex].rwStateEffector.rwMotorCmdInMsg.subscribeTo(
            self.rwMotorTorque.rwMotorTorqueOutMsg)
        SimBase.DynModels[self.spacecraftIndex].thrusterDynamicEffector.cmdsInMsg.subscribeTo(
            self.spacecraftReconfig.onTimeOutMsg)

        SimBase.DynModels[self.spacecraftIndex].mtbEff.mtbCmdInMsg.subscribeTo(self.mtbMomentumManagement.mtbCmdOutMsg)
        SimBase.DynModels[self.spacecraftIndex].mtbEff.magInMsg.subscribeTo(SimBase.EnvModel.magneticField.envOutMsgs[0])

        #TODO add MTB command msg connection here when MTB is added to dynamics

    def zeroGateWayMsgs(self):
        """Zero all FSW gateway message payloads"""
        self.attRefMsg.write(messaging.AttRefMsgPayload())
        self.attGuidMsg.write(messaging.AttGuidMsgPayload())
#        self.mtbParamsInMsg.write(self.mtbConfigParams)
        self.mtbParamsInMsg.write(self.mtbConfigParams)

        # Zero all actuator commands
        self.rwMotorTorque.rwMotorTorqueOutMsg.write(messaging.ArrayMotorTorqueMsgPayload())
        self.spacecraftReconfig.onTimeOutMsg.write(messaging.THRArrayOnTimeCmdMsgPayload())

        # If CMGs are present in the configuration:
        # self.cmgCmdMsg.write(messaging.CMGCmdMsgPayload())
