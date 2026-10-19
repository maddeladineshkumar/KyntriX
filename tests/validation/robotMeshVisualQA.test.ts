import { describe, expect, it } from 'vitest';
import fs from 'fs';
import path from 'path';
import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { ROBOTS_CATALOG, loadRobotById } from '../../src/data/robots';
import type { RobotDefinition } from '../../src/data/schema/robotSchema';
import { forwardKinematics } from '../../src/robotics/kinematics/forwardKinematics';

describe('Authoritative Industrial Robots 3D Mesh & Visual QA Test Suite', () => {
  const loader = new STLLoader();
  const industrialRobots = ROBOTS_CATALOG.filter((r) => !r.id.startsWith('skeleton_'));

  it('verifies catalog contains exactly 22 industrial robots', () => {
    expect(industrialRobots).toHaveLength(22);
  });

  it('ensures loadRobotById loads every single industrial robot without throwing', async () => {
    for (const entry of industrialRobots) {
      const robot = await loadRobotById(entry.id);
      expect(robot).toBeDefined();
      expect(robot.id).toBe(entry.id);
      expect(robot.links.length).toBeGreaterThanOrEqual(robot.dof);
    }
  });

  it('validates every link STL mesh has realistic dimensions and is NOT microscopic or gigantic', async () => {
    for (const entry of industrialRobots) {
      const robot = await loadRobotById(entry.id);

      for (let i = 0; i < robot.links.length; i++) {
        const link = robot.links[i];
        expect(link.meshFile, `${robot.id} link ${link.name} missing meshFile`).toBeDefined();
        if (!link.meshFile) continue;

        const cleanPath = link.meshFile.startsWith('/') ? link.meshFile.slice(1) : link.meshFile;
        const absPath = path.resolve(__dirname, '../../public', cleanPath);
        expect(fs.existsSync(absPath), `${robot.id} link ${link.name} file does not exist at ${absPath}`).toBe(true);

        const buf = fs.readFileSync(absPath);
        const geom = loader.parse(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength));
        geom.computeBoundingBox();
        const rawBox = geom.boundingBox!;
        const rawSize = new THREE.Vector3();
        rawBox.getSize(rawSize);

        const cal = link.calibration || { scale: [1, 1, 1], translation: [0, 0, 0], rotation: [0, 0, 0] };
        const visualSize = new THREE.Vector3(
          rawSize.x * cal.scale[0],
          rawSize.y * cal.scale[1],
          rawSize.z * cal.scale[2]
        );

        const maxVisualDim = Math.max(visualSize.x, visualSize.y, visualSize.z);
        // Visual dimension must be between 5 mm (0.005 m) and 5000 mm (5.0 m)
        // Guard against scale mistakes (e.g. 0.001 on meters -> 0.0001 m invisible dust)
        expect(
          maxVisualDim,
          `${robot.id} link ${link.name} is microscopic (${(maxVisualDim * 1000).toFixed(2)} mm)! Check calibration scale.`
        ).toBeGreaterThan(0.005);

        expect(
          maxVisualDim,
          `${robot.id} link ${link.name} is excessively large (${maxVisualDim.toFixed(2)} m)! Check calibration scale.`
        ).toBeLessThan(5.0);
      }
    }
  });

  it('verifies assembled robot base sits flush on the ground grid (Z = 0)', async () => {
    for (const entry of industrialRobots) {
      const robot = await loadRobotById(entry.id);
      const baseLink = robot.links[0];
      const cleanPath = baseLink.meshFile!.startsWith('/') ? baseLink.meshFile!.slice(1) : baseLink.meshFile!;
      const absPath = path.resolve(__dirname, '../../public', cleanPath);
      const buf = fs.readFileSync(absPath);
      const geom = loader.parse(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength));

      const cal = baseLink.calibration || { scale: [1, 1, 1], translation: [0, 0, 0], rotation: [0, 0, 0] };
      const meshMatrix = new THREE.Matrix4().compose(
        new THREE.Vector3(...cal.translation),
        new THREE.Quaternion().setFromEuler(new THREE.Euler(...cal.rotation)),
        new THREE.Vector3(...cal.scale)
      );

      const baseT = robot.baseTransform ? new THREE.Matrix4().fromArray(robot.baseTransform.toColumnMajorArray()) : new THREE.Matrix4().identity();
      geom.applyMatrix4(baseT.multiply(meshMatrix));
      geom.computeBoundingBox();

      const baseZmin = geom.boundingBox!.min.z;
      // Base link must rest flush on ground within +/- 2.5 cm
      expect(
        Math.abs(baseZmin),
        `${robot.id} base link Z-min (${baseZmin.toFixed(4)} m) is not resting on ground plane!`
      ).toBeLessThan(0.025);
    }
  });

  it('verifies entire assembled robot at Home pose forms a continuous mechanical chain', async () => {
    for (const entry of industrialRobots) {
      const robot = await loadRobotById(entry.id);
      const homeQ = robot.joints.map((j) => j.home);
      const fk = forwardKinematics(robot, homeQ);

      const overallBox = new THREE.Box3();
      const linkCenters: THREE.Vector3[] = [];

      for (let i = 0; i < robot.links.length; i++) {
        const link = robot.links[i];
        if (!link.meshFile) continue;

        const cleanPath = link.meshFile.startsWith('/') ? link.meshFile.slice(1) : link.meshFile;
        const absPath = path.resolve(__dirname, '../../public', cleanPath);
        const buf = fs.readFileSync(absPath);
        const geom = loader.parse(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength));

        const cal = link.calibration || { scale: [1, 1, 1], translation: [0, 0, 0], rotation: [0, 0, 0] };
        const meshMatrix = new THREE.Matrix4().compose(
          new THREE.Vector3(...cal.translation),
          new THREE.Quaternion().setFromEuler(new THREE.Euler(...cal.rotation)),
          new THREE.Vector3(...cal.scale)
        );

        let parentMatrix = new THREE.Matrix4().identity();
        if (i === 0) {
          if (robot.baseTransform) {
            parentMatrix.fromArray(robot.baseTransform.toColumnMajorArray());
          }
        } else {
          const tIdx = i - 1;
          if (tIdx < fk.T.length) {
            parentMatrix.fromArray(fk.T[tIdx].toColumnMajorArray());
          }
        }

        const worldMatrix = parentMatrix.clone().multiply(meshMatrix);
        geom.applyMatrix4(worldMatrix);
        geom.computeBoundingBox();

        overallBox.union(geom.boundingBox!);
        const center = new THREE.Vector3();
        geom.boundingBox!.getCenter(center);
        linkCenters.push(center);
      }

      const totalSize = new THREE.Vector3();
      overallBox.getSize(totalSize);
      const span = totalSize.length();

      // Industrial robot total span must be between 0.3 m and 5.0 m
      expect(
        span,
        `${robot.id} overall span (${span.toFixed(3)} m) is outside expected industrial robot reach [0.3m, 5.0m]!`
      ).toBeGreaterThanOrEqual(0.3);
      expect(
        span,
        `${robot.id} overall span (${span.toFixed(3)} m) is excessively large!`
      ).toBeLessThanOrEqual(5.0);

      // Distance between adjacent link centers must be continuous (no disconnected links)
      for (let k = 1; k < linkCenters.length; k++) {
        const dist = linkCenters[k].distanceTo(linkCenters[k - 1]);
        expect(
          dist,
          `${robot.id} link ${k} is detached from link ${k - 1} (distance: ${dist.toFixed(3)} m)!`
        ).toBeLessThan(2.0);
      }
    }
  });
});
