use crate::Error;
use std::ops::{Add, Mul, Neg, Sub};

/// A three-component physical vector in right-handed Cartesian axes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    /// First component. In guidance coordinates, positive away from the Moon.
    pub x: f64,
    /// Second component. Crossrange in guidance coordinates.
    pub y: f64,
    /// Third component. Downrange in guidance coordinates.
    pub z: f64,
}

impl Vec3 {
    /// Zero vector.
    pub const ZERO: Self = Self::new(0.0, 0.0, 0.0);
    /// Unit vector along the first axis.
    pub const X: Self = Self::new(1.0, 0.0, 0.0);
    /// Unit vector along the second axis.
    pub const Y: Self = Self::new(0.0, 1.0, 0.0);
    /// Unit vector along the third axis.
    pub const Z: Self = Self::new(0.0, 0.0, 1.0);

    /// Construct a vector from its components.
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    /// Scalar product.
    pub fn dot(self, rhs: Self) -> f64 {
        self.x * rhs.x + self.y * rhs.y + self.z * rhs.z
    }

    /// Right-handed vector product.
    pub fn cross(self, rhs: Self) -> Self {
        Self::new(
            self.y * rhs.z - self.z * rhs.y,
            self.z * rhs.x - self.x * rhs.z,
            self.x * rhs.y - self.y * rhs.x,
        )
    }

    /// Euclidean length.
    pub fn norm(self) -> f64 {
        self.x.hypot(self.y).hypot(self.z)
    }

    /// Direction, rejecting zero and non-finite vectors.
    pub fn unit(self) -> Result<Self, Error> {
        let length = self.norm();
        if length == 0.0 {
            return Err(Error::DegenerateGeometry);
        }
        if !length.is_finite() {
            return Err(Error::InvalidInput);
        }
        Self::new(self.x / length, self.y / length, self.z / length).checked()
    }

    pub(crate) fn checked(self) -> Result<Self, Error> {
        if self.x.is_finite() && self.y.is_finite() && self.z.is_finite() {
            Ok(self)
        } else {
            Err(Error::InvalidInput)
        }
    }
}

impl Add for Vec3 {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self::new(self.x + rhs.x, self.y + rhs.y, self.z + rhs.z)
    }
}

impl Sub for Vec3 {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        self + -rhs
    }
}

impl Neg for Vec3 {
    type Output = Self;
    fn neg(self) -> Self {
        self * -1.0
    }
}

impl Mul<f64> for Vec3 {
    type Output = Self;
    fn mul(self, k: f64) -> Self {
        Self::new(self.x * k, self.y * k, self.z * k)
    }
}

/// Orthonormal axes in stable-member coordinates. For CG, the rows are
/// up at the landing site, crossrange and downrange, in that order.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    x: Vec3,
    y: Vec3,
    z: Vec3,
}

impl Frame {
    /// Local axes coincide with the stable member.
    pub const IDENTITY: Self = Self {
        x: Vec3::X,
        y: Vec3::Y,
        z: Vec3::Z,
    };

    /// Align X with `x` and Z with the component of `z` perpendicular to X.
    pub fn from_xz(x: Vec3, z: Vec3) -> Result<Self, Error> {
        let x = x.unit()?;
        let normal = z.unit()?.cross(x);
        if normal.norm() <= 16.0 * f64::EPSILON {
            return Err(Error::DegenerateGeometry);
        }
        let y = normal.unit()?;
        Ok(Self {
            x,
            y,
            z: x.cross(y),
        })
    }

    /// Body axes for IMU gimbal angles in radians, given as X, Y, Z.
    /// The stable-member transformation applies X first, then Z, then Y.
    pub fn from_gimbals(angles: Vec3) -> Result<Self, Error> {
        let (sx, cx) = angles.x.sin_cos();
        let (sy, cy) = angles.y.sin_cos();
        let (sz, cz) = angles.z.sin_cos();
        Self::from_xz(
            Vec3::new(cy * cz, sz, -sy * cz),
            Vec3::new(sy * cx + sx * sz * cy, -sx * cz, cx * cy - sx * sy * sz),
        )
    }

    /// Inverse of [`Self::from_gimbals`] with the middle angle in ±π/2.
    pub fn gimbals(self) -> Vec3 {
        Vec3::new(
            (-self.z.y).atan2(self.y.y),
            (-self.x.z).atan2(self.x.x),
            self.x.y.clamp(-1., 1.).asin(),
        )
    }

    /// First axis expressed in the stable member.
    pub fn x(self) -> Vec3 {
        self.x
    }
    /// Second axis expressed in the stable member.
    pub fn y(self) -> Vec3 {
        self.y
    }
    /// Third axis expressed in the stable member.
    pub fn z(self) -> Vec3 {
        self.z
    }

    /// Matrix times vector (MXV).
    pub fn project(self, v: Vec3) -> Vec3 {
        Vec3::new(self.x.dot(v), self.y.dot(v), self.z.dot(v))
    }

    /// Inverse rotation, the transpose times a local vector (VXM).
    pub fn unproject(self, v: Vec3) -> Vec3 {
        self.x * v.x + self.y * v.y + self.z * v.z
    }
}
