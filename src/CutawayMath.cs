using System;

namespace DirtBike
{
    /// <summary>The uniforms of the cut-away (see <see cref="CutawayShader.Tail"/> for their meaning).</summary>
    public struct CutawayShape
    {
        public float Ax, Ay, Az, Aw;
        public float Bx, By, Bz, Bw;
        public float Cx, Cy, Cz, Cw;
        public float Dx, Dy, Dz, Dw;
        public bool Valid;
    }

    /// <summary>
    /// Geometry of the see-through cut (pure, checked offline). The cut is a truncated cone around the line from
    /// the camera eye to the bike's centre: <see cref="NearRadius"/> wide at the eye (so a leaf block the camera
    /// sits in is cut too), growing to the configured radius at the bike, and ending <see cref="EndGap"/> blocks
    /// in front of the bike centre (measured along the view line), so the bike's own block, the ground it stands on
    /// and everything beside or behind it stay. A cone (not a cylinder) keeps the hole about the size of the bike
    /// on screen: near the camera it is narrow, so the ground under the camera is never touched. The outer
    /// <see cref="RimFeather"/> of the radius and the last <see cref="EndFade"/> blocks before the end are dithered.
    ///
    /// All positions are in the render-origin frame (relative to the player camera position, EntityPlayer.CameraPos),
    /// which is what the chunk shaders' worldPos is: small numbers, so float precision is fine anywhere in the world.
    /// </summary>
    public static class CutawayMath
    {
        public const double NearRadius = 0.5;
        public const double EndGap = 0.8;
        public const double EndFade = 0.6;
        public const double RimFeather = 0.3;
        public const double MinRadius = 0.6, MaxRadius = 3.0;
        /// <summary>The cut needs at least this much room between the eye and its end.</summary>
        public const double MinLength = 0.3;
        /// <summary>Ground kept around the bike: nothing lower than <see cref="GroundKeepHeight"/> above the
        /// wheel-bottom line and within this horizontal distance of the bike centre is cut (with a low camera the
        /// cone's lower edge would otherwise nibble the ground right behind the rear wheel).</summary>
        public const double GroundKeepRadius = 2.5, GroundKeepHeight = 0.1;
        /// <summary>Height of the cut's aim point above the wheel-bottom line: the middle of bike and rider
        /// (wheels at 0, seat top 1.01, rider's head about 2.0).</summary>
        public const double SubjectHeight = 1.0;

        /// <summary>
        /// Eye position of a rigid view matrix (column-major, OpenGL / Mat4d layout: V = [R | -R e]):
        /// e = -R^T t. Only valid for a plain lookAt matrix: the engine post-multiplies its roll rotation without
        /// touching the translation, so with a non-zero roll this is the eye rotated about the X axis. The runtime
        /// uses Camera.CameraEyePos instead; this is kept for the offline checks.
        /// </summary>
        public static bool EyeFromView(double[] m, out double x, out double y, out double z)
        {
            x = y = z = 0;
            if (m == null || m.Length < 16) return false;
            double t0 = m[12], t1 = m[13], t2 = m[14];
            x = -(m[0] * t0 + m[1] * t1 + m[2] * t2);
            y = -(m[4] * t0 + m[5] * t1 + m[6] * t2);
            z = -(m[8] * t0 + m[9] * t1 + m[10] * t2);
            return !(double.IsNaN(x) || double.IsNaN(y) || double.IsNaN(z) || double.IsInfinity(x) || double.IsInfinity(y) || double.IsInfinity(z));
        }

        /// <summary>The cut from eye (ex, ey, ez) towards the subject (sx, sy, sz) = the bike centre at
        /// <see cref="SubjectHeight"/> above its wheel-bottom line; radius at the subject, strength 0..1.</summary>
        public static CutawayShape Build(double ex, double ey, double ez, double sx, double sy, double sz, double radius, double strength)
        {
            var s = new CutawayShape();
            double vx = sx - ex, vy = sy - ey, vz = sz - ez;
            double len = Math.Sqrt(vx * vx + vy * vy + vz * vz);
            double end = len - EndGap;
            if (double.IsNaN(len) || end < MinLength || double.IsNaN(radius) || double.IsNaN(strength)) return s;
            double r = radius < MinRadius ? MinRadius : radius > MaxRadius ? MaxRadius : radius;
            double r0 = Math.Min(NearRadius, r);
            double st = strength < 0 ? 0 : strength > 1 ? 1 : strength;
            s.Ax = (float)ex; s.Ay = (float)ey; s.Az = (float)ez; s.Aw = (float)st;
            s.Bx = (float)(vx / len); s.By = (float)(vy / len); s.Bz = (float)(vz / len); s.Bw = (float)end;
            s.Cx = (float)r0; s.Cy = (float)((r - r0) / len); s.Cz = (float)(1.0 / EndFade); s.Cw = (float)RimFeather;
            s.Dx = (float)sx; s.Dy = (float)(sy - SubjectHeight + GroundKeepHeight); s.Dz = (float)sz;
            s.Dw = (float)(GroundKeepRadius * GroundKeepRadius);
            s.Valid = st > 0;
            return s;
        }

        /// <summary>How much of the fragment at p is kept: 1 = drawn as vanilla, 0 = fully inside the cut
        /// (the dither then removes it everywhere). In between = the dithered edge.</summary>
        public static double Keep(in CutawayShape s, double px, double py, double pz)
        {
            float dx = (float)px - s.Ax, dy = (float)py - s.Ay, dz = (float)pz - s.Az;
            float t = dx * s.Bx + dy * s.By + dz * s.Bz;
            if (t <= 0f || t >= s.Bw) return 1;
            float r = s.Cx + s.Cy * t;
            float q = Math.Max(dx * dx + dy * dy + dz * dz - t * t, 0f);
            if (q >= r * r) return 1;
            float gx = (float)px - s.Dx, gz = (float)pz - s.Dz;
            if ((float)py < s.Dy && gx * gx + gz * gz < s.Dw) return 1;
            float rim = SmoothStep(1f - s.Cw, 1f, (float)Math.Sqrt(q) / r);
            float cap = 1f - Clamp01((s.Bw - t) * s.Cz);
            return 1f - (1f - Math.Max(rim, cap)) * s.Aw;
        }

        /// <summary>The shader's decision for one fragment (mirrors the GLSL, including the 4x4 Bayer dither).</summary>
        public static bool Discard(in CutawayShape s, double px, double py, double pz, int fragX, int fragY)
        {
            if (!(s.Aw > 0f)) return false;
            double keep = Keep(s, px, py, pz);
            if (keep >= 1) return false;
            return keep < Threshold(fragX, fragY);
        }

        /// <summary>4x4 Bayer threshold, (index + 0.5) / 16.</summary>
        public static double Threshold(int fragX, int fragY)
        {
            int bx = fragX & 3, by = fragY & 3;
            int a = bx ^ by;
            int m = ((a & 1) << 3) | ((by & 1) << 2) | (a & 2) | ((by & 2) >> 1);
            return (m + 0.5) / 16.0;
        }

        static float Clamp01(float v) => v < 0f ? 0f : v > 1f ? 1f : v;

        static float SmoothStep(float e0, float e1, float x)
        {
            float t = Clamp01((x - e0) / (e1 - e0));
            return t * t * (3f - 2f * t);
        }
    }
}
