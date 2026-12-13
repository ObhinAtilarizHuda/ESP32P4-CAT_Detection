from pathlib import Path

Import("env")

project = Path(env.subst("$PROJECT_DIR"))
src = project / "src" / "web" / "index.html"
dst = project / "src" / "web_html.cpp"

data = src.read_bytes()
out = []
out.append("#include <cstddef>\n")
out.append("extern const unsigned char web_index_html[] = {\n")
for i in range(0, len(data), 20):
    chunk = data[i : i + 20]
    out.append("    " + ",".join("0x%02x" % b for b in chunk) + ",\n")
out.append("};\n")
out.append("extern const unsigned int web_index_html_len = %d;\n" % len(data))
content = "".join(out)

if not dst.exists() or dst.read_text(encoding="utf-8") != content:
    dst.write_text(content, encoding="utf-8")
    print("Embedded %s (%d bytes) -> %s" % (src.name, len(data), dst.name))
