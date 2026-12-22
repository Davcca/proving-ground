# Bumper recovery and internal contact

The front model uses 57 elements with 14.465 L of effective absorber. The rear compliance estimate uses 40 elements with 7.479 L. The [reference notes](references.md) distinguish the proxy material and estimated installation from vehicle data.

- PASS  The strips connect separate outer and inner parts with positive thickness and no initial preload.

One litre of the proxy material compressed at 8 km/h. Slow pressure is checked separately.

|Strain|Slow kPa|Dynamic J|Recovered J|Permanent J|Rate loss J|
|---:|---:|---:|---:|---:|---:|
|0.250|150.000|70.000|16.458|11.918|41.625|
|0.500|220.000|160.000|41.044|33.581|85.375|
|0.750|460.000|290.000|87.794|71.831|130.375|

- PASS  The pressure and energy knots agree with the proxy. Unloading recovers the stored part. Reloading below the previous peak adds no new set.
- PASS  The expelled layer carries no further load. Work closes to within 0.03 J per litre.

Runs below use the same car and material laws as free driving. Distances are mm at 500 ms from release except for the peak column. Peak cover includes pieces up to separation. Cover and set use only parts that remain attached. Set measures plastic displacement. The beam, drive unit, subframe and brace columns take the largest displacement in each group. Internal impulse sums sliding pairs that find each other during collapse, excluding fixed backing pairs and foam. Balance is unaccounted contact work as a percentage of the initial kinetic energy. These are engineering checks, not measured crash outcomes.

|Target|km/h|Peak cover|Cover|Set|Shed|Peak beam|Beam|Drive|Isolators lost|Subframe|Brace or toe|Stored peak J|Set J|Rate J|Paired points|Internal N s|Broken joints|Balance %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|Full width|2|42.0|8.2|0.0|0|2.2|0.0|0.0|0|0.0|0.0|71.7|35.0|20.4|44|0.0|0|-0.02|
|Full width|6|97.2|29.2|35.4|0|4.8|0.1|0.0|0|0.0|0.0|442.3|358.9|417.2|54|0.0|0|0.27|
|Full width|12|161.7|86.5|96.4|0|12.4|0.3|0.0|0|0.0|0.0|1021.2|2381.6|1642.6|81|0.0|2|0.46|
|Full width|20|219.5|0.0|0.0|157|45.6|23.7|0.0|0|0.6|0.1|995.1|2614.8|1935.3|95|0.0|77|1.07|
|Full width|50|523.9|0.0|0.0|157|347.0|302.0|6.8|0|5.4|0.4|956.7|2720.3|2014.0|164|1058.2|115|0.93|
|Full width|90|884.8|0.1|0.0|157|644.6|552.6|196.4|3|141.7|53.3|869.9|2731.5|2035.5|237|61449.0|123|0.93|
|Full width|120|1030.8|0.7|0.0|157|730.3|667.6|270.5|3|241.5|92.1|932.9|2841.4|2099.7|247|123022.2|129|1.00|
|Front pole|2|52.8|14.2|0.0|0|1.8|0.0|0.0|0|0.0|0.0|48.3|24.5|11.0|38|0.0|0|-0.08|
|Front pole|6|133.2|66.4|71.0|0|4.6|0.1|0.0|0|0.0|0.0|298.1|269.2|217.9|48|0.0|0|0.15|
|Front pole|12|252.4|159.6|172.1|0|36.9|4.4|0.0|0|0.0|0.0|295.1|1274.2|870.0|59|0.0|0|0.33|
|Front pole|20|337.7|229.7|235.5|0|119.6|73.5|0.0|0|0.1|0.0|290.7|1368.5|1120.4|67|0.0|2|0.27|
|Front pole|50|682.8|0.0|0.0|157|457.9|385.7|124.4|3|12.2|2.7|353.1|1481.0|1377.3|150|11249.8|83|0.59|
|Front pole|90|1032.6|0.0|0.0|157|793.8|705.4|297.4|2|284.5|126.7|274.2|1467.1|1540.6|212|145995.1|110|0.06|
|Front pole|120|1148.2|0.0|0.0|157|932.5|846.1|436.8|2|410.1|221.2|223.2|1351.3|1410.2|224|208652.8|216|0.29|
|Rear pole|2|60.8|15.5|5.3|0|1.0|0.0|0.0|0|0.0|0.0|44.2|30.5|13.8|19|0.0|0|-0.13|
|Rear pole|6|127.2|62.8|67.3|0|9.8|0.3|0.0|0|0.1|0.0|150.8|221.5|153.5|25|0.0|0|0.17|
|Rear pole|12|200.5|152.5|136.7|0|18.1|1.9|0.0|0|0.2|0.0|148.4|351.8|302.0|29|0.0|116|0.59|
|Rear pole|20|296.2|221.8|224.8|0|101.1|60.2|0.0|0|0.2|0.1|148.2|374.2|353.8|30|0.0|117|0.50|
|Rear pole|50|651.5|9.6|0.0|111|446.2|381.2|1.5|0|3.3|0.4|139.7|412.5|390.3|97|11545.5|161|0.53|
|Rear pole|90|952.6|817.9|828.5|0|740.6|641.4|186.4|3|261.6|64.9|100.6|422.4|394.4|139|182443.2|224|0.33|
|Rear pole|120|1074.6|915.2|915.2|2|915.0|821.7|284.2|3|406.2|154.9|128.0|425.3|394.4|147|99180.0|354|0.69|

- PASS  All histories stay finite, passive in crush, below the velocity guard and within 2.5% work imbalance. Each load record points to another part.
- PASS  Light taps rebound without breaking joints or reaching the drive unit. No isolation or deployment occurs up to 12 km/h in these three setups.
- PASS  Peak cover motion grows up to 50 km/h. Beyond that the beam continues to travel farther. The pole dents the cover more deeply than the wall at 6 km/h.
- PASS  Both 120 km/h pole strikes engage the drive unit and bulkhead. Inner parts no longer travel through the entire trunk or engine compartment.
