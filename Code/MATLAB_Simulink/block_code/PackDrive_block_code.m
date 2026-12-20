function driveMsg = PackDrive(throttleUs, steeringUs, templateMsg)
driveMsg = templateMsg;
driveMsg.data(1) = int32(throttleUs);
driveMsg.data(2) = int32(steeringUs);
driveMsg.data_SL_Info.CurrentLength = uint32(2);
end
