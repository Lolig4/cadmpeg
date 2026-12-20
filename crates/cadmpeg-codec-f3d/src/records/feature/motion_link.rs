// SPDX-License-Identifier: Apache-2.0

use cadmpeg_ir::scalar::PositiveReal;
use serde::{Deserialize, Serialize};

pub(crate) const ROTATE_Z: u32 = 2;
pub(crate) const SLIDE: u32 = 8;
pub(crate) const SCOPE_TYPE: &str = "29098FE8-08FC-4FD8-9D31-42CF164F73EB";
pub(crate) const SCOPE_TYPE_V2: &str = "BADF6309-013D-48F0-9AB0-0C05FB086CF4";

fn zero_phase() -> f64 {
    0.0
}

fn default_rotate_axes() -> [u32; 2] {
    [ROTATE_Z, ROTATE_Z]
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct DesignLinkedRotations {
    pub(crate) joints: [u32; 2],
    pub(crate) angles: [PositiveReal; 2],
    #[serde(default = "default_rotate_axes")]
    pub(crate) axes: [u32; 2],
    /// The relation's stored offset (radians), as the record keeps it. In the one file
    /// measured it equals the first joint's current motion value minus the second
    /// joint's (rotations, ratio 1) or minus the slide's scaled value (rack and pinion),
    /// that is, the link's relation evaluated at the stored pose.
    #[serde(default = "zero_phase")]
    pub(crate) phase: f64,
}

impl DesignLinkedRotations {
    pub(crate) fn ratio(&self) -> Option<PositiveReal> {
        let [first, second] = self.angles;
        PositiveReal::new(second.get() / first.get())
    }

    pub(crate) fn is_valid(&self) -> bool {
        let [first, second] = self.joints;
        first != 0
            && second != 0
            && first != second
            && self.ratio().is_some()
            && self.phase.is_finite()
            && matches!(
                self.axes,
                [ROTATE_Z, ROTATE_Z] | [ROTATE_Z, SLIDE] | [SLIDE, ROTATE_Z]
            )
    }
}

rewrite_native_record!(DesignLinkedRotations, []; { joints, angles, axes, phase });
