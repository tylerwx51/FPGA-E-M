# Reads `qcvfitter asm --compare` output; CLASSES = the classes that must be 0 (e.g. "abcde" or "bcde").
/^  [a-e]:[a-z]+ +differing/ { n[substr($1, 1, 1)] = $3 }
END {
  ok = 1; s = ""
  for (i = 1; i <= 5; i++) { c = substr("abcde", i, 1); s = s " " c " " (n[c] + 0); if (index(CLASSES, c) && n[c] + 0 != 0) ok = 0 }
  printf "%s:%s (must be 0: %s) -> %s\n", WHAT, s, CLASSES, ok ? "PASS" : "FAIL"
  exit ok ? 0 : 1
}
