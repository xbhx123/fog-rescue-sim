import * as THREE from "three";

export function arena2dToYup(
  xM: number,
  yM: number,
  heightM = 0.0,
  arenaHeightM = 2.4
): THREE.Vector3 {
  return new THREE.Vector3(xM, heightM, arenaHeightM - yM);
}
