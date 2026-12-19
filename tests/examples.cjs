const fs=require('node:fs');
const SixAxis=require('../js/six/arm.js');
const SixExport=require('../js/six/export.js');
const robot=new SixAxis();
const motion=robot.plan(...SixAxis.presets.transfer.slice(1));
const samples = {
  'matlab/robot_arm_simulator.m':SixExport.matlab(robot,motion),
  'arduino/robot_arm_controller/robot_arm_controller.ino':SixExport.arduino(robot,motion,SixExport.defaults())
};
for(const [file,src] of Object.entries(samples)){
  if(process.argv.includes('--write')) fs.writeFileSync(file,src);
  else require('node:assert/strict').equal(fs.readFileSync(file,'utf8').replaceAll('\r\n','\n'),src,file+' is out of date');
}
