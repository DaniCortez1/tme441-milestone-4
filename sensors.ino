/* sensors.ino
*  rangeAndHeadingToTag() - where a tag is, measured from the gripper
*  closestNewTagInView()  - the closest tag in view that hasn't been removed yet
*
*  Camera model (similar triangles / pinhole camera):
*    A tag of real height H [cm] at depth Z [cm] looks h pixels tall:
*        Z = F * H / h      (F = FOCAL_PX)
*    Sideways offset from the camera:  lateral = Z * (pixels from center) / F
*/

/**
 * Read one camera frame and work out where a tag is. The sideways offset
 * and heading are measured from the GRIPPER's center line (the camera sits
 * CAM_RIGHT_CM to the right of it), so the gripper ends up facing the tag.
 * @param tag_id  which tag to look for
 * @return TagPose (status 1 = found, 0 = not in this frame, -1 = camera error)
 */
TagPose rangeAndHeadingToTag(int tag_id) {
  TagPose p = {0, 0, 0, 0, 0, 0, 0, 0};   // default: "not found"

  // 1. Ask the camera for one frame and look for our tag
  if (!cam.request()) {
    p.status = -1;
    return p;
  }
  while (cam.available()) {
    HUSKYLENSResult r = cam.read();
    if (r.ID == tag_id && r.height > 0) {
      p.x = r.xCenter;
      p.h = r.height;
      p.status = 1;
      break;
    }
  }
  if (p.status != 1) return p;

  // 2. Pixels -> position in front of the camera (similar triangles)
  p.depth = FOCAL_PX * TAG_HEIGHT_CM / p.h + RANGE_C;

  // 3. Sideways offset from the GRIPPER: a tag straight ahead of the camera
  //    is CAM_RIGHT_CM to the right of the gripper (right = negative)
  p.lateral = p.depth * (X_CENTER_PX - p.x) / FOCAL_PX - CAM_RIGHT_CM;

  // 4. Camera -> turning center (the camera sits CAM_FORWARD_CM ahead of the axle)
  float fwd = p.depth + CAM_FORWARD_CM;
  p.range   = sqrt(fwd * fwd + p.lateral * p.lateral);
  p.heading = atan2(p.lateral, fwd) * 180.0 / PI;
  return p;
}


/**
 * Read one camera frame and find the CLOSEST tag that hasn't been removed.
 * Uses the same camera math as rangeAndHeadingToTag(), for every tag in view.
 * @return TagPose of the closest new tag, with its ID in .id
 *         (status 1 = found, 0 = no new tag in this frame, -1 = camera error)
 */
TagPose closestNewTagInView() {
  TagPose best = {0, 0, 0, 0, 0, 0, 0, 0};   // default: "nothing new in view"
  if (!cam.request()) {
    best.status = -1;
    return best;
  }

  while (cam.available()) {
    HUSKYLENSResult r = cam.read();
    if (r.ID <= 0 || r.height <= 0) continue;

    // Skip tags whose cube is already out of the pen
    bool already_removed = false;
    for (int i = 0; i < num_removed; i++) {
      if (removed_ids[i] == r.ID) already_removed = true;
    }
    if (already_removed) continue;

    // Where is this tag? (same math as rangeAndHeadingToTag)
    TagPose p = {1, (float)r.xCenter, (float)r.height, 0, 0, 0, 0, r.ID};
    p.depth   = FOCAL_PX * TAG_HEIGHT_CM / p.h + RANGE_C;
    p.lateral = p.depth * (X_CENTER_PX - p.x) / FOCAL_PX - CAM_RIGHT_CM;
    float fwd = p.depth + CAM_FORWARD_CM;
    p.range   = sqrt(fwd * fwd + p.lateral * p.lateral);
    p.heading = atan2(p.lateral, fwd) * 180.0 / PI;

    // Keep the closest one
    if (best.status != 1 || p.range < best.range) best = p;
  }
  return best;
}