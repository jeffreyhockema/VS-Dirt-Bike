using System;
using System.Text;
using System.Text.RegularExpressions;

namespace DirtBike
{
    /// <summary>
    /// The GLSL of the riding camera's see-through cut-away, and the source edit that adds it to a chunk fragment
    /// shader (pure string work, no engine types: the offline checker runs exactly this code on the game's shader
    /// files and compiles the result with glslang).
    ///
    /// The edit renames the vanilla entry point and appends a new one that runs it and then discards the fragment
    /// if it lies inside the cut:
    ///
    ///     void main()  ->  void dirtbikeVanillaMain()
    ///     ... (everything else unchanged) ...
    ///     uniform vec4 dirtbikeCutA; ...            // appended at the end of the file
    ///     void main() { dirtbikeVanillaMain(); if (dirtbikeCutA.w > 0.0 &amp;&amp; dirtbikeCutAway(...)) discard; }
    ///
    /// So the only anchors are "exactly one void main(...) outside comments" and "the stage reads
    /// <c>in vec4 worldPos</c>" (chunkopaque / chunktopsoil / chunktransparent: the fragment position relative to the
    /// player camera position, the same render-origin frame the chunk meshes are drawn in). No vanilla line is
    /// moved or rewritten, so edits other mods make to the same file still apply. The discard comes after the whole
    /// vanilla body, i.e. after every texture lookup: derivatives (mip selection) of the neighbouring pixels of a
    /// dithered edge stay defined.
    ///
    /// With dirtbikeCutA.w == 0 (GLSL's default for an unset uniform, and what the mod uploads whenever the cut
    /// is not wanted) the new main is the vanilla main plus one uniform comparison.
    /// </summary>
    public static class CutawayShader
    {
        public const string UniformA = "dirtbikeCutA";
        public const string UniformB = "dirtbikeCutB";
        public const string UniformC = "dirtbikeCutC";
        public const string UniformD = "dirtbikeCutD";
        const string VanillaMain = "dirtbikeVanillaMain";

        /// <summary>The block shaders the cut is added to. chunkliquid / chunkliquiddepth (water surfaces) and
        /// chunkshadowmap (the shadow pass, so cut blocks still cast their shadows) are left alone.</summary>
        public static readonly string[] Passes = { "chunkopaque", "chunktopsoil", "chunktransparent" };

        public static int PassIndex(string passName)
        {
            if (passName == null) return -1;
            for (int i = 0; i < Passes.Length; i++) if (Passes[i] == passName) return i;
            return -1;
        }

        /// <summary>
        /// Appended after the vanilla code. Uniform lines start on their own line: the engine collects uniform
        /// names with a regex that needs whitespace in front of "uniform" (ShaderProgram.collectUniformNames).
        /// Mirrors <see cref="CutawayMath.Discard"/> operation by operation.
        /// </summary>
        public const string Tail =
            "\n" +
            "// ---- dirtbike: riding camera see-through (blocks between the camera and the bike are cut away)\n" +
            "// A.xyz eye (render origin frame), A.w strength 0..1 (0 = off = vanilla)\n" +
            "// B.xyz unit axis eye -> bike, B.w end of the cut along the axis (blocks from the eye)\n" +
            "// C.x radius at the eye, C.y radius growth per block, C.z 1 / end fade length, C.w rim feather share\n" +
            "// D.xyz ground under the bike centre, D.w squared radius around it in which nothing below D.y is cut\n" +
            "uniform vec4 dirtbikeCutA;\n" +
            "uniform vec4 dirtbikeCutB;\n" +
            "uniform vec4 dirtbikeCutC;\n" +
            "uniform vec4 dirtbikeCutD;\n" +
            "\n" +
            "bool dirtbikeCutAway(vec3 p, vec2 fragXY)\n" +
            "{\n" +
            "\tvec3 d = p - dirtbikeCutA.xyz;\n" +
            "\tfloat t = dot(d, dirtbikeCutB.xyz);\n" +
            "\tif (t <= 0.0 || t >= dirtbikeCutB.w) return false;\n" +
            "\tfloat r = dirtbikeCutC.x + dirtbikeCutC.y * t;\n" +
            "\tfloat q = max(dot(d, d) - t * t, 0.0);\n" +
            "\tif (q >= r * r) return false;\n" +
            "\tvec2 g = p.xz - dirtbikeCutD.xz;\n" +
            "\tif (p.y < dirtbikeCutD.y && dot(g, g) < dirtbikeCutD.w) return false;\n" +
            "\tfloat rim = smoothstep(1.0 - dirtbikeCutC.w, 1.0, sqrt(q) / r);\n" +
            "\tfloat cap = 1.0 - clamp((dirtbikeCutB.w - t) * dirtbikeCutC.z, 0.0, 1.0);\n" +
            "\tfloat keep = 1.0 - (1.0 - max(rim, cap)) * dirtbikeCutA.w;\n" +
            "\t// 4x4 ordered dither (screen-door edge): Bayer index from the bits of (x ^ y, y)\n" +
            "\tivec2 b = ivec2(fragXY) & 3;\n" +
            "\tint a = b.x ^ b.y;\n" +
            "\tint m = ((a & 1) << 3) | ((b.y & 1) << 2) | (a & 2) | ((b.y & 2) >> 1);\n" +
            "\treturn keep < (float(m) + 0.5) / 16.0;\n" +
            "}\n" +
            "\n" +
            "void main()\n" +
            "{\n" +
            "\t" + VanillaMain + "();\n" +
            "\t// only foliage: geometry the engine animates with wind (leaves, branches, bushes, grass, plants);\n" +
            "\t// solid blocks are never cut, so the hole can't open a view into the ground\n" +
            "\tif (dirtbikeCutA.w > 0.0 && (renderFlags & WindModeBitMask) != 0 && dirtbikeCutAway(worldPos.xyz, gl_FragCoord.xy)) discard;\n" +
            "}\n";

        static readonly Regex MainRx = new Regex(@"\bvoid\s+main\s*\(\s*(?:void\s*)?\)", RegexOptions.CultureInvariant);
        static readonly Regex WorldPosRx = new Regex(@"\bin\s+vec4\s+worldPos\s*;", RegexOptions.CultureInvariant);
        static readonly Regex RenderFlagsRx = new Regex(@"\bflat\s+in\s+int\s+renderFlags\s*;", RegexOptions.CultureInvariant);

        public static bool IsInjected(string code) => code != null && code.Contains(VanillaMain);

        /// <summary>
        /// Returns the edited fragment shader source, or null (with the reason) if the anchors are not there, in
        /// which case the shader must be left as it is.
        /// </summary>
        public static string Inject(string code, out string why)
        {
            why = null;
            if (code == null) { why = "no fragment shader"; return null; }
            if (IsInjected(code)) { why = "already injected"; return null; }
            bool[] comment = CommentMask(code);

            Match main = null;
            int count = 0;
            for (Match m = MainRx.Match(code); m.Success; m = m.NextMatch())
            {
                if (comment[m.Index]) continue;
                count++;
                main = m;
            }
            if (count != 1) { why = count == 0 ? "no main() found" : "more than one main()"; return null; }

            bool hasWorldPos = false;
            for (Match m = WorldPosRx.Match(code); m.Success; m = m.NextMatch())
            {
                if (!comment[m.Index]) { hasWorldPos = true; break; }
            }
            if (!hasWorldPos) { why = "no 'in vec4 worldPos' input"; return null; }
            // the foliage test needs the vertex flags and the wind mode mask (vertexflagbits.ash, already expanded
            // into the source when the postfix sees it)
            bool hasFlags = false;
            for (Match m = RenderFlagsRx.Match(code); m.Success; m = m.NextMatch())
            {
                if (!comment[m.Index]) { hasFlags = true; break; }
            }
            if (!hasFlags || !code.Contains("WindModeBitMask")) { why = "no 'flat in int renderFlags' / WindModeBitMask (foliage test impossible)"; return null; }
            if (code.Contains(UniformA)) { why = "uniform name already in use"; return null; }

            var sb = new StringBuilder(code.Length + Tail.Length + 64);
            sb.Append(code, 0, main.Index);
            sb.Append("void ").Append(VanillaMain).Append("()");
            sb.Append(code, main.Index + main.Length, code.Length - main.Index - main.Length);
            // the file may end in a line comment or a preprocessor line without a newline
            sb.Append('\n');
            sb.Append(Tail);
            return sb.ToString();
        }

        /// <summary>true for every char inside a // or /* */ comment.</summary>
        static bool[] CommentMask(string s)
        {
            var mask = new bool[s.Length + 1];
            int i = 0;
            while (i < s.Length)
            {
                if (s[i] == '/' && i + 1 < s.Length && s[i + 1] == '/')
                {
                    while (i < s.Length && s[i] != '\n') mask[i++] = true;
                }
                else if (s[i] == '/' && i + 1 < s.Length && s[i + 1] == '*')
                {
                    int end = s.IndexOf("*/", i + 2, StringComparison.Ordinal);
                    end = end < 0 ? s.Length : end + 2;
                    while (i < end) mask[i++] = true;
                }
                else i++;
            }
            return mask;
        }
    }
}
