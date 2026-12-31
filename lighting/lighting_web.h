#pragma once
static void httpLightingStats(){
  const uint32_t now=millis();
  portENTER_CRITICAL(&lightingSettingsMux);
  const bool permission=lightingPermission,running=lightingState.run.running;
  const uint8_t brakeMode=lightingBrakeMode;
  const uint32_t ok=lightingTxOk,fail=lightingTxFail;
  const bool bodyValid=lightingState.body.valid && uint32_t(now-lightingState.body.ms)<=1500u;
  const bool stalkValid=lightingState.stalk.valid && uint32_t(now-lightingState.stalk.ms)<=500u;
  const uint8_t beamState=lightingState.beam5;
  const bool beamFresh=lightingState.beam5Ms!=0u && uint32_t(now-lightingState.beam5Ms)<=1000u;
  const bool beamLit=beamFresh && lightingHighBeamLitPure(lightingState.beam5,lightingState.beamD4,lightingState.beam5Ms!=0u);
  portEXIT_CRITICAL(&lightingSettingsMux);
  String json;JsonWriterArduino jw(json);jw.boolean("ok",true);jw.boolean("apForcedHighBeam",permission);
  jw.u32("dynamicBrakeMode",brakeMode);jw.boolean("running",running);jw.boolean("apActive",lightingApSnapshot(now));
  jw.boolean("stalkSupported",activeTurnSignalVariant==TURN_SIGNAL_STALK);
  jw.boolean("bodyValid",bodyValid);jw.boolean("stalkValid",stalkValid);
  jw.boolean("beamFresh",beamFresh);jw.u32("beamState",beamState);jw.boolean("beamLit",beamLit);
  jw.u32("txOk",ok);jw.u32("txFail",fail);
  jw.finish();server.send(200,"application/json",json);
}
static void httpLightingUpdate(){
#if defined(P4_ENABLE_LIGHTING) && !P4_ENABLE_LIGHTING
  server.send(403,"application/json","{\"ok\":false,\"error\":\"disabled-by-fork\"}");return;
#endif
  portENTER_CRITICAL(&lightingSettingsMux);bool permission=lightingPermission;uint8_t mode=lightingBrakeMode;portEXIT_CRITICAL(&lightingSettingsMux);
  const bool hasRun=server.hasArg("run");
  if(!server.hasArg("apForcedHighBeam")&&!server.hasArg("dynamicBrakeMode")&&!hasRun){server.send(400,"application/json","{\"error\":\"no-setting\"}");return;}
  if(server.hasArg("apForcedHighBeam")&&!httpBoolArg("apForcedHighBeam",permission)){server.send(400,"application/json","{\"error\":\"invalid-permission\"}");return;}
  if(server.hasArg("dynamicBrakeMode")){
    const String value=server.arg("dynamicBrakeMode");
    if(value!="0"&&value!="1"&&value!="2"){server.send(400,"application/json","{\"error\":\"invalid-brake-mode\"}");return;}
    mode=(uint8_t)value.toInt();
#if defined(P4_ENABLE_DYNAMIC_BRAKE) && !P4_ENABLE_DYNAMIC_BRAKE
    if(mode!=0u){server.send(403,"application/json","{\"ok\":false,\"error\":\"dynamic-brake-disabled-by-fork\"}");return;}
#endif
  }
  if(server.hasArg("apForcedHighBeam")&&permission&&activeTurnSignalVariant!=TURN_SIGNAL_STALK){server.send(409,"application/json","{\"error\":\"stalk-required\"}");return;}
  if(server.hasArg("apForcedHighBeam")||server.hasArg("dynamicBrakeMode")){
    if(!lightingSettingsSave(permission,mode)){server.send(503,"application/json","{\"error\":\"save-failed-or-busy\"}");return;}
  }
  if(hasRun){
    bool runReq=false;
    if(!httpBoolArg("run",runReq)){server.send(400,"application/json","{\"error\":\"invalid-run\"}");return;}
    if(!lightingSetManualRun(runReq)){server.send(409,"application/json","{\"error\":\"ap-or-permission-required\"}");return;}
  }
  httpLightingStats();
}
