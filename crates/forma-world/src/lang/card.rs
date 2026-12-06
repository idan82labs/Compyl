//! The reference card (≤ 900 tokens, measured in `tests/lang_grammar.rs` and with tiktoken
//! in `bench/world/lang/`) and the GBNF grammar for engines with constrained decoding.

/// What an agent reads to write statements.
pub const CARD: &str = r#"WORLD STATEMENTS (tool `world`; `world?` = dry run, applies nothing)
One statement per line or `;`. `#` comments. A patch applies whole or not at all.
`@r41` first = refuse if anything it touches changed after r41. `budget=N` last caps the reply.

make <path> : <what> [W x D x H] [material] [static|dynamic] [key=value]
  what: table desk chair stool sofa bed shelf bookcase cabinet counter island fridge
  wardrobe nightstand lamp vase cup jar book crate rug door plant bench, wall 4m,
  slab 5m x 4m, box 40cm x 30cm x 20cm, M8, a library part, group, room 4m x 3m, like <path>
  keys: at=(x,y,z)m count=N seed=N varied mass= role= yaw=
  books/chairs (a plural) or count=N: a group of N uses, placed in a row
  make each/island : island for each rooms where stem=kitchen and area>=12m2
set <target> key=value ...        change; key~normal(740mm,15mm) stores a distribution
  keys: material mass role scale width depth height size pos x y z yaw density
  friction restitution color finish floor label kind note hour name
put <target> on|in|against|beside|near|under|centred|facing <path> [gap=5cm]
drop <target>                      removes it and everything below it
pattern <path> around <path> count=6 [r=90cm] | along <path> count=5 [step=]
        | grid 4 x 3 [x 2] [step=50mm]          members are uses of one part
fasten <path> to <path> with 4 x M4 [on corners|edge|line]
rule gravity=1.62m/s2 seed=7 reach=2.1m door_clear=90cm
mate couple drive expect profile sweep boss hole round: other tracks (refused until built)

Targets: a path or a selector.
  path: kitchen/table, table (shortest unique suffix), car//bolt_*, bolts[7], @q3
  selector: <source> [in <path>] [where cond and cond ...]
  source: all things parts uses groups rooms chairs (things of that stem) @q3
          things on <path> | unsupported floating failing warning changed
  cond: key=value key!=value key>value (< >= <=); keys: name stem kind material
        mass size height width depth area x y z role finding part
Units are required on every dimensional number: mm cm m km in ft; g kg t lb;
  s ms min h; deg rad turn; m2 m3 l; m/s m/s2 kg/m3 N Nm Pa bar Hz rpm %;
  compounds with / and *: 7.5deg/frame. Vectors: (1,2,0)m or (1m,2m,0m).

Reply = what followed: r42 <changes old->new> · N nodes T ms; findings that appeared
(+FAIL/+WARN, with a literal fix) or cleared (-); moved quantities; defaults said once;
`holds:` what still holds. Errors: ERR CODE Lline verb: expected …; try: <corrected
statement> (near: names) — copy the `try:` text.
ask defaults <path> | ask outline | ask brief | ask find <selector> | ask changed
"#;

/// GBNF (llama.cpp grammar format; also accepted by XGrammar as EBNF with `root`).
pub const GBNF: &str = r#"root      ::= guard? stmt (sep stmt)* budget? ws
guard     ::= "@r" [0-9]+ " "
budget    ::= " budget=" [0-9]+
sep       ::= ws (";" | "\n") ws
stmt      ::= make | set | put | drop | pattern | fasten | rule | pass
make      ::= "make " path " : " word (" " size)? (" " (assign | word))* (" for each " selector)?
size      ::= qty (" x " qty){0,2}
set       ::= "set " target (" " assign)+
put       ::= "put " target " " rel " " path (" " assign)*
rel       ::= "on" | "in" | "against" | "beside" | "near" | "under" | "centred" | "facing"
drop      ::= "drop " target
pattern   ::= "pattern " path " " ("around " path | "along " path | "grid " int (" x " int){1,2}) (" " assign)*
fasten    ::= "fasten " path " to " path " with " int " x " word (" on " word)?
rule      ::= "rule" (" " assign)+
pass      ::= ("mate" | "couple" | "drive" | "expect" | "profile" | "sweep" | "boss" | "hole" | "round" | "split" | "extrude") " " [^;\n]+
target    ::= path | selector
selector  ::= source (" in " path)? (" where " cond (" and " cond)*)?
source    ::= "all" | "things" | "things on " path | word | path | "@q" int
cond      ::= key op value | flag
op        ::= "=" | "!=" | ">=" | "<=" | ">" | "<"
flag      ::= "unsupported" | "floating" | "failing" | "warning" | "finding" | "changed" | "touched" | "dynamic" | "static"
assign    ::= lenkey "=" qty | masskey "=" (qty | "auto") | anglekey "=" qty | timekey "=" qty
            | denskey "=" qty | "gravity=" (qty | vector) | numkey "=" num | veckey "=" vector
            | wordkey "=" (word | string) | key "~" dist
lenkey    ::= "width" | "depth" | "height" | "x" | "y" | "z" | "gap" | "r" | "step" | "length" | "reach" | "door_clear" | "contact_tol"
masskey   ::= "mass"
anglekey  ::= "yaw" | "angle"
timekey   ::= "hour"
denskey   ::= "density" | "air"
numkey    ::= "scale" | "friction" | "restitution" | "count" | "seed" | "fps"
veckey    ::= "pos" | "size" | "at"
wordkey   ::= "material" | "role" | "color" | "finish" | "floor" | "label" | "kind" | "note" | "name" | "varied"
value     ::= qty | num | vector | dist | range | word | string
range     ::= qty ".." qty
dist      ::= ("normal" | "uniform" | "lognormal") "(" value "," value ")" | "choice(" value ("," value)* ")"
vector    ::= "(" value ("," value)* ")" unit?
qty       ::= num unit
num       ::= "-"? [0-9]+ ("." [0-9]+)? ([eE] "-"? [0-9]+)?
int       ::= [0-9]+
unit      ::= uatom (("/" | "*") uatom)*
uatom     ::= ("mm" | "cm" | "m" | "km" | "um" | "in" | "ft" | "kg" | "g" | "mg" | "t" | "lb" | "s" | "ms" | "min" | "h" | "deg" | "rad" | "turn" | "frame" | "l" | "ml" | "N" | "kN" | "Nm" | "J" | "W" | "Pa" | "kPa" | "MPa" | "bar" | "Hz" | "rpm" | "K" | "%") [1-4]?
key       ::= [a-z_] [a-z_0-9]*
word      ::= [A-Za-z_] [A-Za-z0-9_.\-]*
path      ::= pseg ("/" pseg?)*
pseg      ::= [A-Za-z0-9_.*?\-]+ ("[" int "]")?
string    ::= "\"" [^"]* "\""
ws        ::= [ \t]*
"#;

/// The formal grammar in EBNF (the doc prints it).
pub const EBNF: &str = r#"patch    = [ "@r" int ] stmt { (";" | NL) stmt } [ "budget=" int ] ;
stmt     = make | set | put | drop | pattern | fasten | rule | pass ;
make     = "make" path ":" archetype [ size ] { word } { arg } [ "for" "each" selector ]
           { NL INDENT formstmt } ;
size     = qty [ "x" qty [ "x" qty ] ] ;
set      = "set" target assign { assign }
         | "set" path "." key ( "=" | "~" ) value { assign } ;     (* dotted form *)
put      = "put" target relation path { arg } ;
relation = "on" | "in" | "against" | "beside" | "near" | "under" | "centred" | "facing" ;
drop     = "drop" target ;
pattern  = "pattern" path ( ("around" | "along") path | "grid" int "x" int [ "x" int ] ) { arg } ;
fasten   = "fasten" path "to" path "with" int "x" word [ "on" word ] { arg } ;
rule     = "rule" assign { assign } ;
pass     = passhead { any token } ;     (* mate couple drive expect profile sweep boss hole round split extrude *)
target   = path | selector ;
selector = source [ "on" path ] [ "in" path ] [ "where" cond { "and" cond } ] ;
cond     = key op value | flag ;
assign   = key "=" value | key "~" dist ;
arg      = key "=" value ;
value    = qty | number | vector | dist | range | word | string ;
qty      = number unit ;                (* glued: 75cm, 9.81m/s2, 12m2 *)
unit     = atom [ digit ] { ("/" | "*") atom [ digit ] } ;
vector   = "(" value { "," value } ")" [ unit ] ;
dist     = ("normal" | "uniform" | "lognormal") "(" value "," value ")"
         | "choice" "(" value { "," value } ")" ;
range    = value ".." value ;
"#;
