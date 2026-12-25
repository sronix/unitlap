//! Tells which of two distances to the road is shorter without rounding, for the few
//! positions where rounded distances cannot.

/// The factors of x and y in a sum, and what is added to them.
type Linear = [f64; 3];

/// The distance from a position to a straight or to an arc, as the sum of a linear part
/// and `side` times the distance to `center`.
///
/// All numbers of the course are short, so everything that is worked out from them alone
/// here is exact.
#[derive(Clone, Copy)]
pub struct Distance {
    linear: Linear,
    /// 0 for a straight, 1 from outside the circle of an arc and -1 from inside it.
    side: f64,
    center: (f64, f64),
}

/// A finite position from which to compare distances.
#[derive(Clone, Copy)]
pub struct Position {
    x: f64,
    y: f64,
}

impl Position {
    pub fn new(mut x: f64, mut y: f64) -> Self {
        // The products of longer coordinates would not be finite. From so far away only
        // the direction counts, and a power of two keeps it exactly.
        while x.abs().max(y.abs()) > 2.0_f64.powi(400) {
            x *= 2.0_f64.powi(-200);
            y *= 2.0_f64.powi(-200);
        }
        Self { x, y }
    }

    /// The distance to a straight along the x axis at the height `y`.
    pub fn to_straight(self, y: f64) -> Distance {
        let up = if self.y < y { -1.0 } else { 1.0 };
        Distance {
            linear: [0.0, up, -up * y],
            side: 0.0,
            center: (0.0, 0.0),
        }
    }

    pub fn to_arc(self, center: (f64, f64), radius: f64) -> Distance {
        let is_inside = self.sign([0.0, 0.0, radius], -1.0, center) > 0.0;
        let side = if is_inside { -1.0 } else { 1.0 };
        Distance {
            linear: [0.0, 0.0, -side * radius],
            side,
            center,
        }
    }

    /// Whether `a` is less than `b`, both from here.
    pub fn is_less(self, a: Distance, b: Distance) -> bool {
        let rest: Linear = std::array::from_fn(|i| a.linear[i] - b.linear[i]);
        let sign = if b.side == 0.0 {
            self.sign(rest, a.side, a.center)
        } else if a.side == 0.0 {
            self.sign(rest, -b.side, b.center)
        } else {
            // Between two arcs the rest is a number without x and y. Together with the
            // first root it is compared to the second one. If both have the same sign,
            // their squares tell, in which only the first root is left.
            let first = self.sign(rest, a.side, a.center);
            if first == -b.side {
                first
            } else {
                let [_, _, rest] = rest;
                let ((ax, ay), (bx, by)) = (a.center, b.center);
                let constant = rest * rest + ax * ax + ay * ay - bx * bx - by * by;
                let squares = [2.0 * (bx - ax), 2.0 * (by - ay), constant];
                b.side * self.sign(squares, 2.0 * rest * a.side, a.center)
            }
        };
        sign < 0.0
    }

    /// The sign of a linear part and `factor` times the distance to `center`: -1, 0 or 1.
    fn sign(self, linear: Linear, factor: f64, center: (f64, f64)) -> f64 {
        let Self { x, y } = self;
        let [a, b, c] = linear;
        let sign = sign_of_sum([[a, x, 1.0], [b, y, 1.0], [c, 1.0, 1.0]]);
        if factor == 0.0 || (x, y) == center {
            return sign;
        }
        if sign * factor >= 0.0 {
            return factor.signum();
        }
        // The two parts have different signs, so the one with the larger square decides.
        let (u, v) = center;
        let square = factor * factor;
        sign * sign_of_sum([
            [a * a - square, x, x],
            [2.0 * a * b, x, y],
            [b * b - square, y, y],
            [2.0 * (a * c + square * u), x, 1.0],
            [2.0 * (b * c + square * v), y, 1.0],
            [c * c - square * (u * u + v * v), 1.0, 1.0],
        ])
    }
}

/// The sign of the sum of products of three numbers each: -1, 0 or 1.
fn sign_of_sum<const N: usize>(products: [[f64; 3]; N]) -> f64 {
    // The sum so far is that of these parts, which do not overlap and grow. So the last
    // one that is not zero has the sign of all.
    let mut parts = [0.0; 24];
    let mut count = 0;
    let mut add = |mut term: f64| {
        for part in &mut parts[..count] {
            (term, *part) = sum(term, *part);
        }
        parts[count] = term;
        count += 1;
    };
    for [a, b, c] in products {
        let (high, low) = product(b, c);
        for factor in [low, high] {
            let (high, low) = product(a, factor);
            add(low);
            add(high);
        }
    }
    let last = parts.iter().rev().find(|&&part| part != 0.0);
    last.map_or(0.0, |part| part.signum())
}

/// A sum rounded to one number, and what the rounding took away.
fn sum(a: f64, b: f64) -> (f64, f64) {
    let rounded = a + b;
    let from_b = rounded - a;
    (rounded, (a - (rounded - from_b)) + (b - from_b))
}

/// A product rounded to one number, and what the rounding took away.
fn product(a: f64, b: f64) -> (f64, f64) {
    let rounded = a * b;
    (rounded, a.mul_add(b, -rounded))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_sign_of_a_sum_does_not_depend_on_its_size_or_order() {
        let tiny = 2.0_f64.powi(-300);
        for (products, expected) in [
            (
                [[1e100, 1e100, 1.0], [-1e100, 1e100, 1.0], [tiny, 1.0, 1.0]],
                1.0,
            ),
            (
                [[-tiny, tiny, 1.0], [3.0, 1e9, 7.0], [-7.0, 3.0, 1e9]],
                -1.0,
            ),
            ([[0.1, 0.1, 0.1], [-0.1, 0.1, 0.1], [0.0, 1.0, 1.0]], 0.0),
            // (1 + e)(1 - e) is less than 1 by a square that a product rounds away.
            (
                [
                    [1.0, 1.0 + f64::EPSILON, 1.0 - f64::EPSILON],
                    [-1.0, 1.0, 1.0],
                    [0.0, 0.0, 0.0],
                ],
                -1.0,
            ),
        ] {
            let [a, b, c] = products;
            for order in [
                [a, b, c],
                [a, c, b],
                [b, a, c],
                [b, c, a],
                [c, a, b],
                [c, b, a],
            ] {
                assert_eq!(sign_of_sum(order), expected, "{order:?}");
            }
        }
    }
}
