import { NodeIO } from '@gltf-transform/core';
import { ALL_EXTENSIONS, EXTMeshoptCompression } from '@gltf-transform/extensions';
import { dedup, weld, simplify, prune, meshopt, quantize } from '@gltf-transform/functions';
import { MeshoptSimplifier, MeshoptEncoder } from 'meshoptimizer';
const [src, out] = process.argv.slice(2);
await MeshoptSimplifier.ready; await MeshoptEncoder.ready;
const io = new NodeIO().registerExtensions(ALL_EXTENSIONS).registerDependencies({ 'meshopt.encoder': MeshoptEncoder });
const doc = await io.read(src);
const root = doc.getRoot(), nodes = root.listNodes(), scene = root.listScenes()[0];
const N = i => nodes[i];
const FIXED = [1, 3, 5, 7, 9, 15, 17], DISH = 21, ROBOT = 19;
const YAW = [11, 13, 28, 30, 32, 34, 42, 44, 46, 48, 52, 54, 56, 58];
const YAW_SERVO_BODY = [40];
const PITCH = [24, 26, 36, 38, 50, 60, 62];
const PIV = [0, 0, 0.02725];
const top = doc.createNode('Testbed'), fixed = doc.createNode('Fixed'), yaw = doc.createNode('Yaw'), pitch = doc.createNode('Pitch').setTranslation(PIV);
yaw.addChild(pitch); top.addChild(fixed); top.addChild(yaw);
const name = (n, s) => n.setName(s);
for (const i of FIXED) fixed.addChild(N(i));
for (const i of YAW_SERVO_BODY) fixed.addChild(N(i));
name(N(DISH), 'PetriDish'); fixed.addChild(N(DISH));
name(N(ROBOT), 'MicrorobotCAD'); fixed.addChild(N(ROBOT));
for (const i of YAW) yaw.addChild(N(i));
for (const i of PITCH) {
  const n = N(i), t = n.getTranslation(); n.setTranslation([t[0] - PIV[0], t[1] - PIV[1], t[2] - PIV[2]]); pitch.addChild(n);
}
name(N(24), 'MagnetCubeCAD');
// detach old roots
for (const c of scene.listChildren()) scene.removeChild(c);
scene.addChild(top);
N(0).dispose(); N(23).dispose();
await doc.transform(dedup(), weld(), simplify({ simplifier: MeshoptSimplifier, ratio: 0.15, error: 0.0004 }), prune(), quantize());
await io.write(out, doc);
const tris = root.listMeshes().reduce((a, m) => a + m.listPrimitives().reduce((b, p) => b + (p.getIndices()?.getCount() || 0) / 3, 0), 0);
console.log('written', out, 'tris', tris);
